#!/usr/bin/env python3
"""Standalone nominal standing posture holder for Dingo-X (Phase 5 Bringup).

Publishes the locked 12-DOF trailing-knee nominal standing posture
`q_nom = [0.0, 0.7503, -1.4470] * 4` (canonical ordering: FL, FR, RL, RR;
HAA, HFE, KFE) to `/position_controller/commands` at 50 Hz.

To prevent any violent impulse on `position_controller` activation, the node
listens to `/joint_states` and performs a smooth linear ramp over
`ramp_duration_s` (default 0.5 s) from the current joint positions to `q_nom`.
If the robot is already spawned within `start_tolerance_rad` of `q_nom`, it
commands `q_nom` immediately.
"""

from __future__ import annotations

import time
from typing import List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


CANONICAL_JOINT_NAMES: List[str] = [
    "fl_haa_joint",
    "fl_hfe_joint",
    "fl_kfe_joint",
    "fr_haa_joint",
    "fr_hfe_joint",
    "fr_kfe_joint",
    "rl_haa_joint",
    "rl_hfe_joint",
    "rl_kfe_joint",
    "rr_haa_joint",
    "rr_hfe_joint",
    "rr_kfe_joint",
]

DEFAULT_Q_NOM_LEG: List[float] = [0.0, 0.7503, -1.4470]
DEFAULT_HAA_LIMITS: List[float] = [-0.61, 0.61]
DEFAULT_HFE_LIMITS: List[float] = [-0.70, 1.57]
DEFAULT_KFE_LIMITS: List[float] = [-2.53, -0.52]


class StandHoldNode(Node):
    """Publishes smooth-ramped nominal stand joint targets at 50 Hz."""

    def __init__(self) -> None:
        super().__init__("stand_hold_node")

        # Shared robot parameters (from dingo_x_params.yaml or defaults)
        self.declare_parameter("robot.q_nom", DEFAULT_Q_NOM_LEG)
        self.declare_parameter("robot.joint_limits.haa", DEFAULT_HAA_LIMITS)
        self.declare_parameter("robot.joint_limits.hfe", DEFAULT_HFE_LIMITS)
        self.declare_parameter("robot.joint_limits.kfe", DEFAULT_KFE_LIMITS)

        # Node-specific parameters
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("ramp_duration_s", 0.5)
        self.declare_parameter("start_tolerance_rad", 0.02)
        self.declare_parameter("joint_state_wait_timeout_s", 0.5)
        self.declare_parameter("command_topic", "/position_controller/commands")
        self.declare_parameter("joint_states_topic", "/joint_states")

        q_nom_leg = [float(v) for v in self.get_parameter("robot.q_nom").value]
        if len(q_nom_leg) != 3:
            self.get_logger().warning(
                f"Invalid robot.q_nom length ({len(q_nom_leg)}); falling back to {DEFAULT_Q_NOM_LEG}."
            )
            q_nom_leg = list(DEFAULT_Q_NOM_LEG)

        haa_lim = [float(v) for v in self.get_parameter("robot.joint_limits.haa").value]
        hfe_lim = [float(v) for v in self.get_parameter("robot.joint_limits.hfe").value]
        kfe_lim = [float(v) for v in self.get_parameter("robot.joint_limits.kfe").value]
        self._limits = [haa_lim, hfe_lim, kfe_lim] * 4

        self._q_target: List[float] = self._clamp_vector(q_nom_leg * 4)
        self._publish_rate_hz: float = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._ramp_duration_s: float = max(0.0, float(self.get_parameter("ramp_duration_s").value))
        self._start_tolerance_rad: float = max(
            0.0, float(self.get_parameter("start_tolerance_rad").value)
        )
        self._joint_state_wait_timeout_s: float = max(
            0.0, float(self.get_parameter("joint_state_wait_timeout_s").value)
        )

        command_topic = str(self.get_parameter("command_topic").value)
        joint_states_topic = str(self.get_parameter("joint_states_topic").value)

        # Contract Section 5.2 QoS profiles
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

        self._cmd_pub = self.create_publisher(
            Float64MultiArray,
            command_topic,
            control_cmd_qos,
        )
        self._joint_state_sub = self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_state_cb,
            sensor_data_qos,
        )

        self._q_start: Optional[List[float]] = None
        self._ramp_start_ns: Optional[int] = None
        self._ramp_complete: bool = False
        self._init_wall_time: float = time.monotonic()

        self._timer = self.create_timer(1.0 / self._publish_rate_hz, self._timer_cb)
        self.get_logger().info(
            f"stand_hold_node ready: target q_nom={q_nom_leg}, "
            f"rate={self._publish_rate_hz:.1f} Hz, ramp={self._ramp_duration_s:.2f} s "
            f"-> {command_topic}"
        )

    def _clamp_vector(self, q: List[float]) -> List[float]:
        return [
            min(max(val, lim[0]), lim[1])
            for val, lim in zip(q, self._limits)
        ]

    def _joint_state_cb(self, msg: JointState) -> None:
        if self._q_start is not None or self._ramp_complete:
            return
        if len(msg.name) != len(msg.position):
            return

        pos_by_name = dict(zip(msg.name, msg.position))
        if not all(name in pos_by_name for name in CANONICAL_JOINT_NAMES):
            return

        q_curr = [float(pos_by_name[name]) for name in CANONICAL_JOINT_NAMES]
        max_err = max(abs(a - b) for a, b in zip(q_curr, self._q_target))

        self._q_start = self._clamp_vector(q_curr)
        self._ramp_start_ns = self.get_clock().now().nanoseconds

        if self._ramp_duration_s <= 0.0 or max_err <= self._start_tolerance_rad:
            self._ramp_complete = True
            self.get_logger().info(
                f"Initial joints already within {max_err:.4f} rad of q_nom; holding q_nom immediately."
            )
        else:
            self.get_logger().info(
                f"Ramping smoothly from /joint_states (max delta={max_err:.3f} rad) "
                f"to q_nom over {self._ramp_duration_s:.2f} s."
            )

    def _timer_cb(self) -> None:
        if self._ramp_complete:
            q_cmd = self._q_target
        elif self._q_start is None:
            # Wait briefly for initial /joint_states; fall back to q_nom so legs never go limp.
            if (time.monotonic() - self._init_wall_time) < self._joint_state_wait_timeout_s:
                return
            self._ramp_complete = True
            self.get_logger().info(
                "No /joint_states received within startup window; holding q_nom directly."
            )
            q_cmd = self._q_target
        else:
            now_ns = self.get_clock().now().nanoseconds
            assert self._ramp_start_ns is not None
            elapsed_s = max(0.0, (now_ns - self._ramp_start_ns) * 1e-9)
            alpha = min(1.0, elapsed_s / self._ramp_duration_s)
            q_cmd = [
                q0 + alpha * (qt - q0)
                for q0, qt in zip(self._q_start, self._q_target)
            ]
            q_cmd = self._clamp_vector(q_cmd)
            if alpha >= 1.0:
                self._ramp_complete = True
                self.get_logger().info("Nominal standing ramp complete; holding q_nom.")

        cmd_msg = Float64MultiArray()
        cmd_msg.data = list(q_cmd)
        self._cmd_pub.publish(cmd_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StandHoldNode()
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
