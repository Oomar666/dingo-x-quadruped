#!/usr/bin/env python3
"""ROS 2 100 Hz Analytical Inverse Kinematics Node for Dingo-X.

Subscribes to:
  - `/quadruped/foot_targets` (`quadruped_interfaces/msg/FootTargets`, CONTROL_CMD QoS)
  - `/quadruped/body_pose_cmd` (`quadruped_interfaces/msg/BodyPoseCmd`, CONTROL_CMD QoS)
  - `/joint_states` (`sensor_msgs/msg/JointState`, SENSOR_DATA QoS)

Publishes:
  - `/position_controller/commands` (`std_msgs/msg/Float64MultiArray`, CONTROL_CMD QoS)
    in canonical 12-DOF order `[fl_haa..fl_kfe, fr_haa..fr_kfe, rl_haa..rl_kfe, rr_haa..rr_kfe]`.

Implements Section 3 & Section 5 of `docs/ARCHITECTURE_CONTRACT.md`:
  - Treats `FootTargets.z_reflex_offset` purely as diagnostic telemetry (vertical reflex
    offsets are already applied to `FootTargets.foot_positions[:, 2]` by `gait_generator.py`).
  - Defaults to neutral `BodyPose(0, 0, h_nom, 0, 0, 0)` until `/quadruped/body_pose_cmd`
    receives a message (zero double-counting of `h_nom`, seamless Phases 6-8 operation).
  - Initializes smoothly from measured `/joint_states` and enforces per-cycle velocity
    rate limiting `|q_cmd - q_prev| <= velocity_limit * dt`.
  - Rejects non-finite (NaN/Inf) incoming commands safely while holding the last valid pose.
"""

from __future__ import annotations

import math
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from quadruped_interfaces.msg import BodyPoseCmd, FootTargets
from quadruped_kinematics.leg_kinematics import (
    BodyPose,
    CANONICAL_JOINTS,
    LEG_NAMES,
    LegKinematics,
    RobotGeometry,
)


DEFAULT_VELOCITY_LIMIT_RADS: float = 7.87
DEFAULT_CLAMP_WARN_PERIOD_S: float = 5.0


def _parse_limit_pair(values: object, fallback: Tuple[float, float]) -> Tuple[float, float]:
    """Validate a 2-element `[lower, upper]` joint limit parameter."""
    try:
        seq = [float(v) for v in values]  # type: ignore[union-attr]
        if len(seq) == 2 and all(math.isfinite(v) for v in seq) and seq[0] < seq[1]:
            return (seq[0], seq[1])
    except (TypeError, ValueError):
        pass
    return fallback


class IKSolverNode(Node):
    """100 Hz analytical body + leg IK solver publishing canonical 12-DOF joint targets."""

    def __init__(self) -> None:
        super().__init__("ik_solver_node")

        # ------------------------------------------------------------------
        # 1. Declare & load parameters from dingo_x_params.yaml (or defaults)
        # ------------------------------------------------------------------
        self.declare_parameter("robot.l_body_x", 0.2233)
        self.declare_parameter("robot.w_body_y", 0.1220)
        self.declare_parameter("robot.l1", 0.0520)
        self.declare_parameter("robot.l2", 0.1300)
        self.declare_parameter("robot.l3", 0.1381)
        self.declare_parameter("robot.r_foot", 0.0140)
        self.declare_parameter("robot.h_nom", 0.2150)
        self.declare_parameter("robot.joint_limits.haa", [-0.61, 0.61])
        self.declare_parameter("robot.joint_limits.hfe", [-0.70, 1.57])
        self.declare_parameter("robot.joint_limits.kfe", [-2.53, -0.52])
        self.declare_parameter("robot.actuator.velocity_limit", DEFAULT_VELOCITY_LIMIT_RADS)
        self.declare_parameter("robot.actuator.velocity_limit_rads", DEFAULT_VELOCITY_LIMIT_RADS)

        self.declare_parameter("control_rate_hz", 100.0)
        self.declare_parameter("enable_rate_limit", True)
        self.declare_parameter("publish_stand_until_cmd", True)
        self.declare_parameter("enable_workspace_clamp", True)
        self.declare_parameter("foot_targets_topic", "/quadruped/foot_targets")
        self.declare_parameter("body_pose_cmd_topic", "/quadruped/body_pose_cmd")
        self.declare_parameter("command_topic", "/position_controller/commands")
        self.declare_parameter("joint_states_topic", "/joint_states")

        haa_limits = _parse_limit_pair(
            self.get_parameter("robot.joint_limits.haa").value, (-0.61, 0.61)
        )
        hfe_limits = _parse_limit_pair(
            self.get_parameter("robot.joint_limits.hfe").value, (-0.70, 1.57)
        )
        kfe_limits = _parse_limit_pair(
            self.get_parameter("robot.joint_limits.kfe").value, (-2.53, -0.52)
        )

        # Support both `robot.actuator.velocity_limit` and `robot.actuator.velocity_limit_rads`
        vel_param = float(self.get_parameter("robot.actuator.velocity_limit").value)
        vel_rads_param = float(self.get_parameter("robot.actuator.velocity_limit_rads").value)
        if not math.isclose(vel_param, DEFAULT_VELOCITY_LIMIT_RADS, rel_tol=0.0, abs_tol=1e-9):
            velocity_limit = vel_param
        else:
            velocity_limit = vel_rads_param
        if not math.isfinite(velocity_limit) or velocity_limit <= 0.0:
            self.get_logger().warning(
                f"Invalid velocity_limit ({velocity_limit}); falling back to "
                f"{DEFAULT_VELOCITY_LIMIT_RADS} rad/s."
            )
            velocity_limit = DEFAULT_VELOCITY_LIMIT_RADS

        self._geometry = RobotGeometry(
            l_body_x=float(self.get_parameter("robot.l_body_x").value),
            w_body_y=float(self.get_parameter("robot.w_body_y").value),
            l1=float(self.get_parameter("robot.l1").value),
            l2=float(self.get_parameter("robot.l2").value),
            l3=float(self.get_parameter("robot.l3").value),
            r_foot=float(self.get_parameter("robot.r_foot").value),
            h_nom=float(self.get_parameter("robot.h_nom").value),
            haa_limits=haa_limits,
            hfe_limits=hfe_limits,
            kfe_limits=kfe_limits,
            velocity_limit=velocity_limit,
        )
        self._kinematics = LegKinematics(self._geometry)

        control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        if not math.isfinite(control_rate_hz) or control_rate_hz <= 0.0:
            self.get_logger().warning(
                f"Invalid control_rate_hz ({control_rate_hz}); falling back to 100.0 Hz."
            )
            control_rate_hz = 100.0
        self._control_rate_hz: float = control_rate_hz
        self._dt: float = 1.0 / self._control_rate_hz
        self._velocity_limit: float = velocity_limit
        self._max_step_rad: float = self._velocity_limit * self._dt
        self._enable_rate_limit: bool = bool(self.get_parameter("enable_rate_limit").value)
        self._publish_stand_until_cmd: bool = bool(
            self.get_parameter("publish_stand_until_cmd").value
        )
        self._enable_workspace_clamp: bool = bool(
            self.get_parameter("enable_workspace_clamp").value
        )

        foot_targets_topic = str(self.get_parameter("foot_targets_topic").value)
        body_pose_cmd_topic = str(self.get_parameter("body_pose_cmd_topic").value)
        command_topic = str(self.get_parameter("command_topic").value)
        joint_states_topic = str(self.get_parameter("joint_states_topic").value)

        # ------------------------------------------------------------------
        # 2. Internal command & state buffers
        # ------------------------------------------------------------------
        self._foot_targets_base: np.ndarray = np.vstack(
            [self._kinematics.nominal_foot_body(i) for i in range(4)]
        )
        self._z_reflex_offset: np.ndarray = np.zeros(4, dtype=float)
        self._has_foot_cmd: bool = False

        # Neutral BodyPose default (z_height = h_nom) for standalone Phases 6-8
        self._body_pose: BodyPose = BodyPose(
            x_offset=0.0,
            y_offset=0.0,
            z_height=self._geometry.h_nom,
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
        )

        self._q_measured: Optional[np.ndarray] = None
        self._q_prev: Optional[np.ndarray] = None
        self._last_clamp_warn_time: float = -DEFAULT_CLAMP_WARN_PERIOD_S

        # ------------------------------------------------------------------
        # 3. Contract Section 5.2 QoS profiles, pubs & subs
        # ------------------------------------------------------------------
        control_cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_data_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self._foot_targets_sub = self.create_subscription(
            FootTargets,
            foot_targets_topic,
            self._foot_targets_cb,
            control_cmd_qos,
        )
        self._body_pose_sub = self.create_subscription(
            BodyPoseCmd,
            body_pose_cmd_topic,
            self._body_pose_cb,
            control_cmd_qos,
        )
        self._joint_states_sub = self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_states_cb,
            sensor_data_qos,
        )
        self._cmd_pub = self.create_publisher(
            Float64MultiArray,
            command_topic,
            control_cmd_qos,
        )

        self._timer = self.create_timer(self._dt, self._control_loop_cb)

        self.get_logger().info(
            f"ik_solver_node started: rate={self._control_rate_hz:.1f} Hz, "
            f"h_nom={self._geometry.h_nom:.4f} m, "
            f"rate_limit={'ON' if self._enable_rate_limit else 'OFF'} "
            f"({self._velocity_limit:.2f} rad/s, max_step={self._max_step_rad:.4f} rad/tick), "
            f"publish_stand_until_cmd={self._publish_stand_until_cmd}"
        )

    def _foot_targets_cb(self, msg: FootTargets) -> None:
        """Validate and store incoming 4-leg foot targets + per-leg Z reflex offsets."""
        if len(msg.foot_positions) != 4 or len(msg.z_reflex_offset) != 4:
            self.get_logger().error(
                f"Rejected FootTargets with unexpected array lengths: "
                f"foot_positions={len(msg.foot_positions)}, "
                f"z_reflex_offset={len(msg.z_reflex_offset)}."
            )
            return

        positions = np.empty((4, 3), dtype=float)
        for i in range(4):
            pt = msg.foot_positions[i]
            positions[i, 0] = float(pt.x)
            positions[i, 1] = float(pt.y)
            positions[i, 2] = float(pt.z)

        z_reflex = np.asarray(msg.z_reflex_offset, dtype=float)

        if not (np.all(np.isfinite(positions)) and np.all(np.isfinite(z_reflex))):
            self.get_logger().error(
                "Rejected non-finite (NaN/Inf) FootTargets message; holding last valid command."
            )
            return

        self._foot_targets_base = positions
        self._z_reflex_offset = z_reflex
        self._has_foot_cmd = True

    def _body_pose_cb(self, msg: BodyPoseCmd) -> None:
        """Validate and store incoming body pose correction."""
        vals = (
            float(msg.x_offset),
            float(msg.y_offset),
            float(msg.z_height),
            float(msg.roll),
            float(msg.pitch),
            float(msg.yaw),
        )
        if not all(math.isfinite(v) for v in vals):
            self.get_logger().error(
                "Rejected non-finite (NaN/Inf) BodyPoseCmd message; holding last valid pose."
            )
            return

        self._body_pose = BodyPose(
            x_offset=vals[0],
            y_offset=vals[1],
            z_height=vals[2],
            roll=vals[3],
            pitch=vals[4],
            yaw=vals[5],
        )

    def _joint_states_cb(self, msg: JointState) -> None:
        """Track latest measured canonical 12-joint positions for smooth startup."""
        if len(msg.name) != len(msg.position) or len(msg.name) < len(CANONICAL_JOINTS):
            return

        pos_by_name = dict(zip(msg.name, msg.position))
        if not all(name in pos_by_name for name in CANONICAL_JOINTS):
            return

        q_meas = np.array([float(pos_by_name[name]) for name in CANONICAL_JOINTS], dtype=float)
        if not np.all(np.isfinite(q_meas)):
            self.get_logger().error("Ignored non-finite /joint_states sample.")
            return

        self._q_measured = q_meas
        if self._q_prev is None:
            # Seed previous command from actual joint state before the first published tick
            self._q_prev = q_meas.copy()

    def _compute_effective_foot_targets(self) -> np.ndarray:
        """Return foot targets in `base_link` (`z_reflex_offset` is telemetry-only)."""
        return self._foot_targets_base.copy()

    def _apply_rate_limit(self, q_target: np.ndarray) -> np.ndarray:
        """Clamp per-cycle joint delta to `velocity_limit * dt` when enabled."""
        if self._q_prev is None:
            if self._q_measured is not None:
                self._q_prev = self._q_measured.copy()
            else:
                return q_target.copy()

        if not self._enable_rate_limit:
            return q_target.copy()

        delta = np.clip(q_target - self._q_prev, -self._max_step_rad, self._max_step_rad)
        return self._q_prev + delta

    def _maybe_warn_clamped(self, reachable_4: np.ndarray) -> None:
        """Emit a 5.0 s throttled warning whenever any leg target is clamped."""
        if bool(np.all(reachable_4)):
            return

        now = time.monotonic()
        if (now - self._last_clamp_warn_time) < DEFAULT_CLAMP_WARN_PERIOD_S:
            return

        self._last_clamp_warn_time = now
        clamped_legs: List[str] = [
            LEG_NAMES[i] for i in range(4) if not bool(reachable_4[i])
        ]
        self.get_logger().warning(
            f"Workspace/ROM clamping active on leg(s): {', '.join(clamped_legs)}"
        )

    def _control_loop_cb(self) -> None:
        """Solve 12-DOF analytical IK, apply velocity rate limiting, and publish commands."""
        if not self._has_foot_cmd and not self._publish_stand_until_cmd:
            return

        p_eff = self._compute_effective_foot_targets()
        try:
            q_target, reachable_4, _ = self._kinematics.solve_all_legs(
                p_eff,
                body_pose=self._body_pose,
                clamp_workspace=self._enable_workspace_clamp,
                clamp_limits=True,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                f"IK solver exception ({exc}); holding last valid joint command."
            )
            if self._q_prev is not None and np.all(np.isfinite(self._q_prev)):
                self._publish_joint_command(self._q_prev)
            return

        if not np.all(np.isfinite(q_target)):
            self.get_logger().error(
                "IK solver produced non-finite joint angles; holding last valid command."
            )
            if self._q_prev is not None and np.all(np.isfinite(self._q_prev)):
                self._publish_joint_command(self._q_prev)
            return

        self._maybe_warn_clamped(reachable_4)

        q_cmd = self._apply_rate_limit(q_target)
        if not np.all(np.isfinite(q_cmd)):
            self.get_logger().error(
                "Rate-limited command is non-finite; skipping publish."
            )
            return

        self._q_prev = q_cmd.copy()
        self._publish_joint_command(q_cmd)

    def _publish_joint_command(self, q_12: np.ndarray) -> None:
        msg = Float64MultiArray()
        msg.data = [float(v) for v in q_12]
        self._cmd_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = IKSolverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
