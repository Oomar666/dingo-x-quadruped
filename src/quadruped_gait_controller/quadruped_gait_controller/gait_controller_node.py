#!/usr/bin/env python3
"""ROS 2 100 Hz Gait Controller Node for Dingo-X.

Implements Sections 5.2-5.6 of `docs/ARCHITECTURE_CONTRACT.md`:

Subscriptions:
  - `/cmd_vel` (`geometry_msgs/msg/Twist`, CONTROL_CMD QoS)
  - `/quadruped/foot_contacts` (`quadruped_interfaces/msg/FootContacts`, STATE_PUB QoS)

Publishers (100 Hz, ROS clock dt clamped to [0.0, 0.05] s):
  - `/quadruped/foot_targets` (`quadruped_interfaces/msg/FootTargets`, CONTROL_CMD QoS, `base_link`)
  - `/quadruped/gait_state` (`quadruped_interfaces/msg/GaitState`, STATE_PUB QoS, `base_link`)

Services:
  - `/quadruped/set_gait` (`quadruped_interfaces/srv/SetGait`)
  - `/quadruped/emergency_stop` (`std_srvs/srv/SetBool`)
  - `/quadruped/reset_pose` (`std_srvs/srv/Trigger`)
"""

from __future__ import annotations

import math
from typing import Any, Dict, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger

from quadruped_gait_controller.gait_generator import (
    GaitCommand,
    GaitConfig,
    GaitGenerator,
    GaitMode,
)
from quadruped_interfaces.msg import FootContacts, FootTargets, GaitState
from quadruped_interfaces.srv import SetGait
from quadruped_kinematics.leg_kinematics import RobotGeometry


MAX_STEP_DT_S: float = 0.05
CMD_VEL_TIMEOUT_DECAY_TAU_S: float = 0.12
CMD_VEL_ZERO_EPS: float = 1e-4
Z_REFLEX_MIN_M: float = -0.045
Z_REFLEX_MAX_M: float = 0.035

VALID_SET_GAIT_MODES: Tuple[int, ...] = (
    int(GaitMode.STAND),
    int(GaitMode.CRAWL),
    int(GaitMode.TROT),
    int(GaitMode.CROUCH),
)


class GaitControllerNode(Node):
    """100 Hz ROS 2 gait scheduler node publishing FootTargets and GaitState."""

    def __init__(self) -> None:
        super().__init__("gait_controller_node")

        # ------------------------------------------------------------------
        # 1. Declare & load parameters matching dingo_x_params.yaml
        # ------------------------------------------------------------------
        self.declare_parameter("robot.l_body_x", 0.2233)
        self.declare_parameter("robot.w_body_y", 0.1220)
        self.declare_parameter("robot.l1", 0.0520)
        self.declare_parameter("robot.l2", 0.1300)
        self.declare_parameter("robot.l3", 0.1381)
        self.declare_parameter("robot.r_foot", 0.0140)
        self.declare_parameter("robot.h_nom", 0.2150)
        self.declare_parameter("robot.h_crouch", 0.1450)

        self.declare_parameter("gait.trot.frequency_hz", 1.6)
        self.declare_parameter("gait.trot.duty_factor", 0.50)
        self.declare_parameter("gait.trot.max_stride_m", 0.11)
        self.declare_parameter("gait.trot.step_height_m", 0.038)

        self.declare_parameter("gait.crawl.frequency_hz", 0.65)
        self.declare_parameter("gait.crawl.duty_factor", 0.75)
        self.declare_parameter("gait.crawl.max_stride_m", 0.08)
        self.declare_parameter("gait.crawl.step_height_m", 0.035)

        self.declare_parameter("control_rate_hz", 100.0)
        self.declare_parameter("cmd_vel_timeout_s", 1.0)
        self.declare_parameter("initial_mode", int(GaitMode.STAND))
        self.declare_parameter("max_vx_mps", 0.35)
        self.declare_parameter("max_vy_mps", 0.18)
        self.declare_parameter("max_vyaw_rads", 0.80)
        self.declare_parameter("base_frame_id", "base_link")

        self._geometry = RobotGeometry(
            l_body_x=float(self.get_parameter("robot.l_body_x").value),
            w_body_y=float(self.get_parameter("robot.w_body_y").value),
            l1=float(self.get_parameter("robot.l1").value),
            l2=float(self.get_parameter("robot.l2").value),
            l3=float(self.get_parameter("robot.l3").value),
            r_foot=float(self.get_parameter("robot.r_foot").value),
            h_nom=float(self.get_parameter("robot.h_nom").value),
            h_crouch=float(self.get_parameter("robot.h_crouch").value),
        )

        self._gait_config = GaitConfig.from_robot_geometry(
            self._geometry,
            trot_freq_hz=float(self.get_parameter("gait.trot.frequency_hz").value),
            trot_duty_factor=float(self.get_parameter("gait.trot.duty_factor").value),
            trot_max_stride_m=float(self.get_parameter("gait.trot.max_stride_m").value),
            trot_step_height_m=float(self.get_parameter("gait.trot.step_height_m").value),
            crawl_freq_hz=float(self.get_parameter("gait.crawl.frequency_hz").value),
            crawl_duty_factor=float(self.get_parameter("gait.crawl.duty_factor").value),
            crawl_max_stride_m=float(self.get_parameter("gait.crawl.max_stride_m").value),
            crawl_step_height_m=float(self.get_parameter("gait.crawl.step_height_m").value),
        )

        control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        if not math.isfinite(control_rate_hz) or control_rate_hz <= 0.0:
            self.get_logger().warning(
                f"Invalid control_rate_hz ({control_rate_hz}); falling back to 100.0 Hz."
            )
            control_rate_hz = 100.0
        self._control_rate_hz: float = control_rate_hz
        self._timer_period_s: float = 1.0 / self._control_rate_hz

        cmd_vel_timeout_s = float(self.get_parameter("cmd_vel_timeout_s").value)
        if not math.isfinite(cmd_vel_timeout_s) or cmd_vel_timeout_s < 0.0:
            self.get_logger().warning(
                f"Invalid cmd_vel_timeout_s ({cmd_vel_timeout_s}); falling back to 1.0 s."
            )
            cmd_vel_timeout_s = 1.0
        self._cmd_vel_timeout_s: float = cmd_vel_timeout_s

        raw_initial_mode = int(self.get_parameter("initial_mode").value)
        try:
            initial_mode = GaitMode(raw_initial_mode)
        except ValueError:
            self.get_logger().warning(
                f"Invalid initial_mode ({raw_initial_mode}); falling back to STAND (0)."
            )
            initial_mode = GaitMode.STAND

        self._max_vx_mps: float = max(0.0, float(self.get_parameter("max_vx_mps").value))
        self._max_vy_mps: float = max(0.0, float(self.get_parameter("max_vy_mps").value))
        self._max_vyaw_rads: float = max(0.0, float(self.get_parameter("max_vyaw_rads").value))
        self._base_frame_id: str = str(self.get_parameter("base_frame_id").value) or "base_link"

        # ------------------------------------------------------------------
        # 2. Initialize GaitGenerator & runtime state
        # ------------------------------------------------------------------
        self._generator = GaitGenerator(config=self._gait_config)
        if initial_mode != GaitMode.STAND:
            if initial_mode == GaitMode.ESTOP:
                self._generator.set_estop(True)
            else:
                self._generator.set_mode(initial_mode)

        # Commanded & active velocities [vx, vy, wz]
        self._target_vel: np.ndarray = np.zeros(3, dtype=float)
        self._active_vel: np.ndarray = np.zeros(3, dtype=float)
        self._has_cmd_vel: bool = False
        self._last_cmd_vel_time_s: Optional[float] = None
        self._cmd_vel_timed_out: bool = False

        # Latest foot contact state (remains None until contact_monitor_node publishes)
        self._latest_contact_state: Optional[Dict[str, Any]] = None
        self._latest_z_reflex_override: Optional[np.ndarray] = None

        # ROS clock timestamp tracking for deterministic dt clamping
        self._last_step_time_ns: Optional[int] = None

        # ------------------------------------------------------------------
        # 3. Contract Section 5.2 QoS profiles, pubs, subs, services
        # ------------------------------------------------------------------
        control_cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        state_pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._cmd_vel_sub = self.create_subscription(
            Twist,
            "/cmd_vel",
            self._cmd_vel_cb,
            control_cmd_qos,
        )
        self._foot_contacts_sub = self.create_subscription(
            FootContacts,
            "/quadruped/foot_contacts",
            self._foot_contacts_cb,
            state_pub_qos,
        )

        self._foot_targets_pub = self.create_publisher(
            FootTargets,
            "/quadruped/foot_targets",
            control_cmd_qos,
        )
        self._gait_state_pub = self.create_publisher(
            GaitState,
            "/quadruped/gait_state",
            state_pub_qos,
        )

        self._set_gait_srv = self.create_service(
            SetGait,
            "/quadruped/set_gait",
            self._set_gait_cb,
        )
        self._estop_srv = self.create_service(
            SetBool,
            "/quadruped/emergency_stop",
            self._emergency_stop_cb,
        )
        self._reset_pose_srv = self.create_service(
            Trigger,
            "/quadruped/reset_pose",
            self._reset_pose_cb,
        )

        self._timer = self.create_timer(self._timer_period_s, self._control_loop_cb)

        self.get_logger().info(
            f"gait_controller_node started: rate={self._control_rate_hz:.1f} Hz, "
            f"initial_mode={self._generator.mode.name}, "
            f"cmd_vel_timeout={self._cmd_vel_timeout_s:.2f} s, "
            f"trot=({self._gait_config.trot_freq_hz:.2f} Hz, "
            f"beta={self._gait_config.trot_duty_factor:.2f}, "
            f"h={self._gait_config.trot_step_height_m:.3f} m), "
            f"crawl=({self._gait_config.crawl_freq_hz:.2f} Hz, "
            f"beta={self._gait_config.crawl_duty_factor:.2f}, "
            f"h={self._gait_config.crawl_step_height_m:.3f} m)"
        )

    # ------------------------------------------------------------------
    # Internal Helpers
    # ------------------------------------------------------------------
    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _zero_velocities(self) -> None:
        self._target_vel[:] = 0.0
        self._active_vel[:] = 0.0
        self._has_cmd_vel = False
        self._last_cmd_vel_time_s = None
        self._cmd_vel_timed_out = False

    def _update_velocity_watchdog(self, now_s: float, dt: float) -> np.ndarray:
        """Smoothly zero velocity when `/cmd_vel` exceeds `cmd_vel_timeout_s`."""
        if (
            self._cmd_vel_timeout_s > 0.0
            and self._has_cmd_vel
            and self._last_cmd_vel_time_s is not None
        ):
            if now_s < self._last_cmd_vel_time_s:
                # Simulation clock reset
                self._last_cmd_vel_time_s = now_s
            elif (now_s - self._last_cmd_vel_time_s) > self._cmd_vel_timeout_s:
                if not self._cmd_vel_timed_out:
                    self._cmd_vel_timed_out = True
                    self.get_logger().info(
                        f"/cmd_vel watchdog timed out after {self._cmd_vel_timeout_s:.2f} s; "
                        f"smoothly zeroing velocity while holding {self._generator.mode.name} mode."
                    )
                self._target_vel[:] = 0.0

        if self._cmd_vel_timed_out:
            if dt > 0.0:
                alpha = 1.0 - math.exp(-dt / CMD_VEL_TIMEOUT_DECAY_TAU_S)
                self._active_vel += alpha * (self._target_vel - self._active_vel)
                self._active_vel[np.abs(self._active_vel) < CMD_VEL_ZERO_EPS] = 0.0
        else:
            self._active_vel[:] = self._target_vel

        return self._active_vel

    # ------------------------------------------------------------------
    # Subscription Callbacks
    # ------------------------------------------------------------------
    def _cmd_vel_cb(self, msg: Twist) -> None:
        """Update commanded `(vx, vy, wz)` and refresh watchdog timestamp."""
        if self._generator.mode == GaitMode.ESTOP:
            self._zero_velocities()
            return

        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        wz = float(msg.angular.z)
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
            self.get_logger().error(
                "Rejected non-finite (NaN/Inf) /cmd_vel Twist message; holding last velocity."
            )
            return

        if self._max_vx_mps > 0.0:
            vx = max(-self._max_vx_mps, min(self._max_vx_mps, vx))
        if self._max_vy_mps > 0.0:
            vy = max(-self._max_vy_mps, min(self._max_vy_mps, vy))
        if self._max_vyaw_rads > 0.0:
            wz = max(-self._max_vyaw_rads, min(self._max_vyaw_rads, wz))

        self._target_vel[0] = vx
        self._target_vel[1] = vy
        self._target_vel[2] = wz
        self._active_vel[:] = self._target_vel
        self._has_cmd_vel = True
        self._last_cmd_vel_time_s = self._now_sec()
        self._cmd_vel_timed_out = False

    def _foot_contacts_cb(self, msg: FootContacts) -> None:
        """Store latest debounced per-leg contact feedback for `GaitGenerator.step()`."""
        if (
            len(msg.in_contact) != 4
            or len(msg.early_touchdown) != 4
            or len(msg.late_touchdown) != 4
            or len(msg.contact_z_estimate) != 4
        ):
            self.get_logger().error("Rejected FootContacts message with invalid array lengths.")
            return

        contact_z = np.asarray(msg.contact_z_estimate, dtype=float)
        if not np.all(np.isfinite(contact_z)):
            self.get_logger().error("Rejected non-finite FootContacts.contact_z_estimate.")
            return

        in_contact = np.asarray([bool(v) for v in msg.in_contact], dtype=bool)
        early_td = np.asarray([bool(v) for v in msg.early_touchdown], dtype=bool)
        late_td = np.asarray([bool(v) for v in msg.late_touchdown], dtype=bool)

        self._latest_contact_state = {
            "in_contact": in_contact,
            "early_touchdown": early_td,
            "late_touchdown": late_td,
            "contact_z_estimate": contact_z,
        }

        # Derive per-leg vertical step-down reflex override from contact_z_estimate - z_nom
        # when late_touchdown is active (or while holding an adapted step-down in stance).
        z_nom = self._gait_config.z_nom
        z_override = np.zeros(4, dtype=float)
        for i in range(4):
            if late_td[i] or (in_contact[i] and not early_td[i] and contact_z[i] < z_nom):
                z_override[i] = float(
                    np.clip(contact_z[i] - z_nom, Z_REFLEX_MIN_M, Z_REFLEX_MAX_M)
                )
        self._latest_z_reflex_override = z_override

    # ------------------------------------------------------------------
    # Service Callbacks (Section 5.4)
    # ------------------------------------------------------------------
    def _set_gait_cb(
        self, request: SetGait.Request, response: SetGait.Response
    ) -> SetGait.Response:
        """Switch mode (`0..3`) with optional `frequency_hz` / `step_height_m` overrides."""
        req_mode = int(request.mode)
        req_freq = float(request.frequency_hz)
        req_height = float(request.step_height_m)

        if self._generator.mode == GaitMode.ESTOP:
            response.success = False
            response.message = (
                "Cannot switch gait mode while E-stop (MODE_ESTOP) is active. "
                "Release E-stop via /quadruped/emergency_stop first."
            )
            self.get_logger().warning(response.message)
            return response

        if req_mode not in VALID_SET_GAIT_MODES:
            response.success = False
            response.message = (
                f"Invalid gait mode {req_mode}. Valid modes for /quadruped/set_gait are "
                "0 (STAND), 1 (CRAWL), 2 (TROT), 3 (CROUCH)."
            )
            self.get_logger().warning(response.message)
            return response

        if not math.isfinite(req_freq) or req_freq < 0.0:
            response.success = False
            response.message = (
                f"Invalid frequency_hz ({req_freq}); must be finite and >= 0.0 "
                "(0.0 keeps default)."
            )
            self.get_logger().warning(response.message)
            return response

        if not math.isfinite(req_height) or req_height < 0.0:
            response.success = False
            response.message = (
                f"Invalid step_height_m ({req_height}); must be finite and >= 0.0 "
                "(0.0 keeps default)."
            )
            self.get_logger().warning(response.message)
            return response

        ok, msg = self._generator.set_mode(
            GaitMode(req_mode),
            frequency_hz=req_freq,
            step_height_m=req_height,
        )
        response.success = ok
        response.message = msg
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return response

    def _emergency_stop_cb(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        """Engage (`data=True`) or release (`data=False`) software E-stop (`MODE_ESTOP`)."""
        engage = bool(request.data)
        self._zero_velocities()
        ok, msg = self._generator.set_estop(engage)
        response.success = ok
        response.message = msg
        if engage:
            self.get_logger().warning(msg)
        else:
            self.get_logger().info(msg)
        return response

    def _reset_pose_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Clear non-estop velocity and smoothly transition to `MODE_STAND` nominal pose."""
        if self._generator.mode == GaitMode.ESTOP:
            response.success = False
            response.message = (
                "Cannot reset pose while E-stop (MODE_ESTOP) is active. "
                "Release E-stop via /quadruped/emergency_stop first."
            )
            self.get_logger().warning(response.message)
            return response

        self._zero_velocities()
        ok, msg = self._generator.reset_to_stand()
        response.success = ok
        response.message = msg
        self.get_logger().info(msg)
        return response

    # ------------------------------------------------------------------
    # 100 Hz Control Loop
    # ------------------------------------------------------------------
    def _control_loop_cb(self) -> None:
        """Advance GaitGenerator using ROS clock dt clamped to [0.0, 0.05] s and publish."""
        now_time = self.get_clock().now()
        now_ns = now_time.nanoseconds
        now_s = now_ns * 1e-9

        if self._last_step_time_ns is None or now_ns < self._last_step_time_ns:
            dt = 0.0
        else:
            dt = (now_ns - self._last_step_time_ns) * 1e-9
        self._last_step_time_ns = now_ns
        dt = max(0.0, min(MAX_STEP_DT_S, dt))

        vel = self._update_velocity_watchdog(now_s, dt)
        cmd = GaitCommand(vx=float(vel[0]), vy=float(vel[1]), wz=float(vel[2]))

        try:
            output = self._generator.step(
                dt=dt,
                cmd=cmd,
                contact_state=self._latest_contact_state,
                z_reflex_override=self._latest_z_reflex_override,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"GaitGenerator.step() raised exception: {exc}")
            return

        if not (
            np.all(np.isfinite(output.foot_positions_body))
            and np.all(np.isfinite(output.z_reflex_offset))
            and math.isfinite(output.cycle_phase)
            and np.all(np.isfinite(output.leg_phase))
            and math.isfinite(output.gait_frequency_hz)
            and math.isfinite(output.duty_factor)
        ):
            self.get_logger().error("Non-finite output from GaitGenerator; skipping publish.")
            return

        stamp_msg = now_time.to_msg()

        # Publish /quadruped/foot_targets (CONTROL_CMD QoS)
        foot_msg = FootTargets()
        foot_msg.header.stamp = stamp_msg
        foot_msg.header.frame_id = self._base_frame_id
        for i in range(4):
            pt = Point()
            pt.x = float(output.foot_positions_body[i, 0])
            pt.y = float(output.foot_positions_body[i, 1])
            pt.z = float(output.foot_positions_body[i, 2])
            foot_msg.foot_positions[i] = pt
        foot_msg.in_stance = [bool(v) for v in output.in_stance]
        foot_msg.z_reflex_offset = [float(v) for v in output.z_reflex_offset]
        self._foot_targets_pub.publish(foot_msg)

        # Publish /quadruped/gait_state (STATE_PUB QoS)
        state_msg = GaitState()
        state_msg.header.stamp = stamp_msg
        state_msg.header.frame_id = self._base_frame_id
        state_msg.mode = int(output.mode)
        state_msg.cycle_phase = float(output.cycle_phase % 1.0)
        state_msg.leg_phase = [float(v % 1.0) for v in output.leg_phase]
        state_msg.expected_stance = [bool(v) for v in output.in_stance]
        state_msg.gait_frequency_hz = float(output.gait_frequency_hz)
        state_msg.duty_factor = float(output.duty_factor)
        self._gait_state_pub.publish(state_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GaitControllerNode()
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
