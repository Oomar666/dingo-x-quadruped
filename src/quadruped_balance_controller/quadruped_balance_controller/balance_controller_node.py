#!/usr/bin/env python3
"""ROS 2 Active Balance Controller & Support Polygon HUD Node for Dingo-X.

Implements Sections 5.1-5.6 of `docs/ARCHITECTURE_CONTRACT.md`:

Subscriptions:
  - `/quadruped/body_rpy` (`geometry_msgs/msg/Vector3Stamped`, STATE_PUB)
  - `/imu/data_filtered` (`sensor_msgs/msg/Imu`, STATE_PUB)
  - `/joint_states` (`sensor_msgs/msg/JointState`, SENSOR_DATA)
  - `/quadruped/gait_state` (`quadruped_interfaces/msg/GaitState`, STATE_PUB)
  - `/quadruped/foot_contacts` (`quadruped_interfaces/msg/FootContacts`, STATE_PUB)

Publishers:
  - `/quadruped/body_pose_cmd` (`quadruped_interfaces/msg/BodyPoseCmd`, CONTROL_CMD, 100 Hz)
  - `/quadruped/balance_status` (`quadruped_interfaces/msg/BalanceStatus`, STATE_PUB, 100 Hz)
  - `/quadruped/stability_markers` (`visualization_msgs/msg/MarkerArray`, STATE_PUB, 20 Hz)

Services:
  - `/quadruped/set_stabilization` (`quadruped_interfaces/srv/SetStabilization`)
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from quadruped_balance_controller.balance_pid import (
    AxisPidConfig,
    BalanceController,
    BalancePidConfig,
)
from quadruped_balance_controller.support_polygon import (
    SupportPolygonResult,
    compute_support_polygon,
)
from quadruped_interfaces.msg import BalanceStatus, BodyPoseCmd, FootContacts, GaitState
from quadruped_interfaces.srv import SetStabilization
from quadruped_kinematics.leg_kinematics import (
    CANONICAL_JOINTS,
    LegKinematics,
    RobotGeometry,
)


MAX_CONTROL_DT_S: float = 0.05
MIN_CONTROL_DT_S: float = 1e-4
MARGIN_GREEN_THRESHOLD_M: float = 0.015
DEFAULT_IMU_TIMEOUT_S: float = 0.25


def _status_color(margin_m: float) -> ColorRGBA:
    """Map signed stability margin to RViz HUD color (green / amber / red)."""
    if margin_m > MARGIN_GREEN_THRESHOLD_M:
        return ColorRGBA(r=0.10, g=0.85, b=0.20, a=0.95)
    if margin_m >= 0.0:
        return ColorRGBA(r=0.95, g=0.70, b=0.05, a=0.95)
    return ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.95)


class BalanceControllerNode(Node):
    """100 Hz decoupled roll/pitch body-leveling PID and 20 Hz stability HUD."""

    def __init__(self) -> None:
        super().__init__("balance_controller_node")

        # ------------------------------------------------------------------
        # 1. Declare & load parameters from dingo_x_params.yaml
        # ------------------------------------------------------------------
        self.declare_parameter("robot.l_body_x", 0.2233)
        self.declare_parameter("robot.w_body_y", 0.1220)
        self.declare_parameter("robot.l1", 0.0520)
        self.declare_parameter("robot.l2", 0.1300)
        self.declare_parameter("robot.l3", 0.1381)
        self.declare_parameter("robot.r_foot", 0.0140)
        self.declare_parameter("robot.h_nom", 0.2150)
        self.declare_parameter("robot.h_crouch", 0.1450)

        self.declare_parameter("balance_pid.roll_kp", 0.40)
        self.declare_parameter("balance_pid.roll_ki", 2.20)
        self.declare_parameter("balance_pid.roll_kd", 0.035)
        self.declare_parameter("balance_pid.pitch_kp", 0.40)
        self.declare_parameter("balance_pid.pitch_ki", 2.20)
        self.declare_parameter("balance_pid.pitch_kd", 0.035)
        self.declare_parameter("balance_pid.deriv_lpf_hz", 15.0)
        self.declare_parameter("balance_pid.max_corr_rad", 0.26)
        self.declare_parameter("balance_pid.anti_windup_limit", 0.26)

        self.declare_parameter("control_rate_hz", 100.0)
        self.declare_parameter("hud_rate_hz", 20.0)
        self.declare_parameter("enable_body_leveling", True)
        self.declare_parameter("enable_contact_reflex", True)
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("imu_timeout_s", DEFAULT_IMU_TIMEOUT_S)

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
        self._kinematics = LegKinematics(self._geometry)

        deriv_lpf_hz = float(self.get_parameter("balance_pid.deriv_lpf_hz").value)
        max_corr_rad = float(self.get_parameter("balance_pid.max_corr_rad").value)
        anti_windup = float(self.get_parameter("balance_pid.anti_windup_limit").value)

        pid_cfg = BalancePidConfig(
            roll=AxisPidConfig(
                kp=float(self.get_parameter("balance_pid.roll_kp").value),
                ki=float(self.get_parameter("balance_pid.roll_ki").value),
                kd=float(self.get_parameter("balance_pid.roll_kd").value),
                deriv_lpf_hz=deriv_lpf_hz,
                max_corr_rad=max_corr_rad,
                anti_windup_limit=anti_windup,
            ),
            pitch=AxisPidConfig(
                kp=float(self.get_parameter("balance_pid.pitch_kp").value),
                ki=float(self.get_parameter("balance_pid.pitch_ki").value),
                kd=float(self.get_parameter("balance_pid.pitch_kd").value),
                deriv_lpf_hz=deriv_lpf_hz,
                max_corr_rad=max_corr_rad,
                anti_windup_limit=anti_windup,
            ),
        )

        enable_body_leveling = bool(self.get_parameter("enable_body_leveling").value)
        self._enable_contact_reflex: bool = bool(
            self.get_parameter("enable_contact_reflex").value
        )
        self._base_frame_id: str = (
            str(self.get_parameter("base_frame_id").value) or "base_link"
        )

        control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        if not math.isfinite(control_rate_hz) or control_rate_hz <= 0.0:
            control_rate_hz = 100.0
        hud_rate_hz = float(self.get_parameter("hud_rate_hz").value)
        if not math.isfinite(hud_rate_hz) or hud_rate_hz <= 0.0:
            hud_rate_hz = 20.0

        self._control_rate_hz: float = control_rate_hz
        self._hud_rate_hz: float = hud_rate_hz
        imu_timeout_s = float(self.get_parameter("imu_timeout_s").value)
        if not math.isfinite(imu_timeout_s) or imu_timeout_s <= 0.0:
            imu_timeout_s = DEFAULT_IMU_TIMEOUT_S
        self._imu_timeout_s: float = imu_timeout_s
        self._controller = BalanceController(
            config=pid_cfg,
            enabled=enable_body_leveling,
        )

        # ------------------------------------------------------------------
        # 2. Internal runtime state
        # ------------------------------------------------------------------
        self._roll_rad: float = 0.0
        self._pitch_rad: float = 0.0
        self._yaw_rad: float = 0.0
        self._roll_rate: Optional[float] = None
        self._pitch_rate: Optional[float] = None
        self._last_imu_time_s: Optional[float] = None
        self._last_roll_cmd: float = 0.0
        self._last_pitch_cmd: float = 0.0
        self._pid_hold_reason: Optional[str] = None

        self._gait_mode: int = GaitState.MODE_STAND
        self._expected_stance: List[bool] = [True, True, True, True]
        self._measured_contacts: Optional[List[bool]] = None

        # Nominal foot positions in base_link until first valid /joint_states
        self._foot_positions_body: List[np.ndarray] = [
            self._kinematics.nominal_foot_body(i) for i in range(4)
        ]

        self._last_control_time_s: Optional[float] = None
        self._latest_polygon: SupportPolygonResult = compute_support_polygon(
            foot_positions_body=self._foot_positions_body,
            in_stance=self._expected_stance,
            roll_rad=0.0,
            pitch_rad=0.0,
        )

        # ------------------------------------------------------------------
        # 3. Contract Section 5.2 QoS profiles, subs, pubs, service & timers
        # ------------------------------------------------------------------
        sensor_data_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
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

        self._body_rpy_sub = self.create_subscription(
            Vector3Stamped,
            "/quadruped/body_rpy",
            self._body_rpy_callback,
            state_pub_qos,
        )
        self._imu_filtered_sub = self.create_subscription(
            Imu,
            "/imu/data_filtered",
            self._imu_filtered_callback,
            state_pub_qos,
        )
        self._joint_states_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_states_callback,
            sensor_data_qos,
        )
        self._gait_state_sub = self.create_subscription(
            GaitState,
            "/quadruped/gait_state",
            self._gait_state_callback,
            state_pub_qos,
        )
        self._foot_contacts_sub = self.create_subscription(
            FootContacts,
            "/quadruped/foot_contacts",
            self._foot_contacts_callback,
            state_pub_qos,
        )

        self._body_pose_cmd_pub = self.create_publisher(
            BodyPoseCmd,
            "/quadruped/body_pose_cmd",
            control_cmd_qos,
        )
        self._balance_status_pub = self.create_publisher(
            BalanceStatus,
            "/quadruped/balance_status",
            state_pub_qos,
        )
        self._stability_markers_pub = self.create_publisher(
            MarkerArray,
            "/quadruped/stability_markers",
            state_pub_qos,
        )

        self._set_stab_srv = self.create_service(
            SetStabilization,
            "/quadruped/set_stabilization",
            self._set_stabilization_callback,
        )

        self._control_timer = self.create_timer(
            1.0 / self._control_rate_hz,
            self._control_timer_callback,
        )
        self._hud_timer = self.create_timer(
            1.0 / self._hud_rate_hz,
            self._hud_timer_callback,
        )

        self.get_logger().info(
            f"balance_controller_node started (rate={self._control_rate_hz:.1f} Hz, "
            f"hud={self._hud_rate_hz:.1f} Hz, leveling={enable_body_leveling}, "
            f"reflex={self._enable_contact_reflex}, frame='{self._base_frame_id}')"
        )

    # ------------------------------------------------------------------
    # Subscription Callbacks
    # ------------------------------------------------------------------
    def _body_rpy_callback(self, msg: Vector3Stamped) -> None:
        r, p, y = float(msg.vector.x), float(msg.vector.y), float(msg.vector.z)
        if math.isfinite(r) and math.isfinite(p) and math.isfinite(y):
            self._roll_rad = r
            self._pitch_rad = p
            self._yaw_rad = y
            self._last_imu_time_s = float(self.get_clock().now().nanoseconds) * 1e-9

    def _imu_filtered_callback(self, msg: Imu) -> None:
        wx = float(msg.angular_velocity.x)
        wy = float(msg.angular_velocity.y)
        if math.isfinite(wx) and math.isfinite(wy):
            self._roll_rate = wx
            self._pitch_rate = wy

    def _joint_states_callback(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        joint_map = dict(zip(msg.name, msg.position))
        try:
            q_all = [float(joint_map[name]) for name in CANONICAL_JOINTS]
        except KeyError:
            return
        if not all(math.isfinite(val) for val in q_all):
            return

        self._foot_positions_body = [
            self._kinematics.foot_in_body_frame(q_all[3 * i : 3 * i + 3], i)
            for i in range(4)
        ]

    def _gait_state_callback(self, msg: GaitState) -> None:
        self._gait_mode = int(msg.mode)
        if len(msg.expected_stance) == 4:
            self._expected_stance = [bool(s) for s in msg.expected_stance]

    def _foot_contacts_callback(self, msg: FootContacts) -> None:
        if len(msg.in_contact) == 4:
            self._measured_contacts = [bool(c) for c in msg.in_contact]

    # ------------------------------------------------------------------
    # Service Callback
    # ------------------------------------------------------------------
    def _set_stabilization_callback(
        self,
        request: SetStabilization.Request,
        response: SetStabilization.Response,
    ) -> SetStabilization.Response:
        enable_leveling = bool(request.enable_body_leveling)
        enable_reflex = bool(request.enable_contact_reflex)
        self._controller.set_enabled(enable_leveling)
        self._enable_contact_reflex = enable_reflex

        response.success = True
        response.message = (
            f"Stabilization updated: body_leveling={enable_leveling}, "
            f"contact_reflex={enable_reflex}."
        )
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------
    # 100 Hz Control & Telemetry Loop
    # ------------------------------------------------------------------
    def _active_stance_flags(self) -> List[bool]:
        if self._measured_contacts is not None:
            return self._measured_contacts
        return self._expected_stance

    def _control_timer_callback(self) -> None:
        now = self.get_clock().now()
        now_s = float(now.nanoseconds) * 1e-9

        if self._last_control_time_s is None:
            dt = 1.0 / self._control_rate_hz
        else:
            raw_dt = now_s - self._last_control_time_s
            dt = (
                1.0 / self._control_rate_hz
                if raw_dt <= 0.0 or not math.isfinite(raw_dt)
                else max(MIN_CONTROL_DT_S, min(MAX_CONTROL_DT_S, raw_dt))
            )
        self._last_control_time_s = now_s

        # Guard against integrator windup during E-STOP or stale/missing IMU data
        hold_reason: Optional[str] = None
        if self._gait_mode == GaitState.MODE_ESTOP:
            hold_reason = "MODE_ESTOP active"
        elif self._last_imu_time_s is None:
            hold_reason = "awaiting first /quadruped/body_rpy"
        else:
            if now_s < self._last_imu_time_s:
                self._last_imu_time_s = now_s
            elif (now_s - self._last_imu_time_s) > self._imu_timeout_s:
                hold_reason = (
                    f"IMU stale ({now_s - self._last_imu_time_s:.2f} s > "
                    f"{self._imu_timeout_s:.2f} s)"
                )

        if hold_reason is not None:
            if self._pid_hold_reason != hold_reason:
                self._pid_hold_reason = hold_reason
                self.get_logger().warning(
                    f"Freezing balance PID output (anti-windup guard): {hold_reason}."
                )
            roll_cmd = self._last_roll_cmd
            pitch_cmd = self._last_pitch_cmd
        else:
            if self._pid_hold_reason is not None:
                self.get_logger().info(
                    f"Resuming balance PID updates (cleared guard: {self._pid_hold_reason})."
                )
                self._pid_hold_reason = None

            # During dynamic 1.6 Hz 2-leg trotting, filter out the zero-mean gait
            # step oscillation (tau = 0.50 s, fc ~ 0.32 Hz) and apply 0.25x error
            # gain scheduling (Kp_eff=0.10, Ki_eff=0.55 -> -33 dB at 1.6 Hz gait
            # frequency while preserving 0 deg steady-state DC slope error).
            # Full-bandwidth PID is used in STAND and CRAWL.
            if self._gait_mode == GaitState.MODE_TROT:
                alpha_trot = dt / (0.50 + dt)
                self._trot_roll_lpf = getattr(self, "_trot_roll_lpf", self._roll_rad)
                self._trot_pitch_lpf = getattr(self, "_trot_pitch_lpf", self._pitch_rad)
                self._trot_roll_lpf += alpha_trot * (self._roll_rad - self._trot_roll_lpf)
                self._trot_pitch_lpf += alpha_trot * (self._pitch_rad - self._trot_pitch_lpf)
                pid_roll_in = 0.25 * self._trot_roll_lpf
                pid_pitch_in = 0.25 * self._trot_pitch_lpf
                pid_roll_rate = 0.0
                pid_pitch_rate = 0.0
            else:
                self._trot_roll_lpf = self._roll_rad
                self._trot_pitch_lpf = self._pitch_rad
                pid_roll_in = self._roll_rad
                pid_pitch_in = self._pitch_rad
                pid_roll_rate = self._roll_rate
                pid_pitch_rate = self._pitch_rate

            out = self._controller.update(
                roll_meas=pid_roll_in,
                pitch_meas=pid_pitch_in,
                dt=dt,
                roll_des=0.0,
                pitch_des=0.0,
                roll_rate=pid_roll_rate,
                pitch_rate=pid_pitch_rate,
            )
            roll_cmd = float(out.roll_cmd)
            pitch_cmd = float(out.pitch_cmd)
            self._last_roll_cmd = roll_cmd
            self._last_pitch_cmd = pitch_cmd

        stance_flags = self._active_stance_flags()
        poly = compute_support_polygon(
            foot_positions_body=self._foot_positions_body,
            in_stance=stance_flags,
            roll_rad=self._roll_rad,
            pitch_rad=self._pitch_rad,
        )
        self._latest_polygon = poly

        h_target = (
            self._geometry.h_crouch
            if self._gait_mode == GaitState.MODE_CROUCH
            else self._geometry.h_nom
        )
        stamp_msg = now.to_msg()

        pose_cmd = BodyPoseCmd()
        pose_cmd.header.stamp = stamp_msg
        pose_cmd.header.frame_id = self._base_frame_id
        pose_cmd.x_offset = 0.0
        pose_cmd.y_offset = 0.0
        pose_cmd.z_height = float(h_target)
        pose_cmd.roll = roll_cmd
        pose_cmd.pitch = pitch_cmd
        pose_cmd.yaw = 0.0
        self._body_pose_cmd_pub.publish(pose_cmd)

        status_msg = BalanceStatus()
        status_msg.header.stamp = stamp_msg
        status_msg.header.frame_id = self._base_frame_id
        status_msg.stabilization_enabled = bool(self._controller.enabled)
        status_msg.contact_reflex_enabled = bool(self._enable_contact_reflex)
        status_msg.roll_rad = float(self._roll_rad)
        status_msg.pitch_rad = float(self._pitch_rad)
        status_msg.roll_cmd_rad = roll_cmd
        status_msg.pitch_cmd_rad = pitch_cmd
        status_msg.stability_margin_m = float(poly.stability_margin_m)
        status_msg.stance_leg_count = int(poly.stance_count)
        self._balance_status_pub.publish(status_msg)

    # ------------------------------------------------------------------
    # 20 Hz RViz2 Support Polygon & Stability Margin HUD
    # ------------------------------------------------------------------
    def _hud_timer_callback(self) -> None:
        poly = self._latest_polygon
        stamp_msg = self.get_clock().now().to_msg()
        color = _status_color(poly.stability_margin_m)

        markers: List[Marker] = []

        # 1. Support polygon closed LINE_STRIP
        poly_marker = Marker()
        poly_marker.header.stamp = stamp_msg
        poly_marker.header.frame_id = self._base_frame_id
        poly_marker.ns = "support_polygon"
        poly_marker.id = 0
        poly_marker.type = Marker.LINE_STRIP
        if poly.hull_xy.shape[0] >= 2:
            poly_marker.action = Marker.ADD
            poly_marker.scale.x = 0.008
            poly_marker.color = color
            poly_marker.pose.orientation.w = 1.0
            for pt in poly.hull_xy:
                poly_marker.points.append(
                    Point(x=float(pt[0]), y=float(pt[1]), z=float(poly.z_plane))
                )
            if poly.hull_xy.shape[0] >= 3:
                first = poly.hull_xy[0]
                poly_marker.points.append(
                    Point(x=float(first[0]), y=float(first[1]), z=float(poly.z_plane))
                )
        else:
            poly_marker.action = Marker.DELETE
        markers.append(poly_marker)

        # 2. Projected CoM SPHERE on support plane
        com_x, com_y = poly.com_proj_xy
        com_marker = Marker()
        com_marker.header.stamp = stamp_msg
        com_marker.header.frame_id = self._base_frame_id
        com_marker.ns = "com_projection"
        com_marker.id = 1
        com_marker.type = Marker.SPHERE
        com_marker.action = Marker.ADD
        com_marker.pose.position.x = float(com_x)
        com_marker.pose.position.y = float(com_y)
        com_marker.pose.position.z = float(poly.z_plane)
        com_marker.pose.orientation.w = 1.0
        com_marker.scale.x = 0.022
        com_marker.scale.y = 0.022
        com_marker.scale.z = 0.022
        com_marker.color = color
        markers.append(com_marker)

        # 3. Gravity plumb ARROW from base_link origin to projected CoM
        plumb_marker = Marker()
        plumb_marker.header.stamp = stamp_msg
        plumb_marker.header.frame_id = self._base_frame_id
        plumb_marker.ns = "gravity_plumb"
        plumb_marker.id = 2
        plumb_marker.type = Marker.ARROW
        plumb_marker.action = Marker.ADD
        plumb_marker.pose.orientation.w = 1.0
        plumb_marker.points = [
            Point(x=0.0, y=0.0, z=0.0),
            Point(x=float(com_x), y=float(com_y), z=float(poly.z_plane)),
        ]
        plumb_marker.scale.x = 0.006
        plumb_marker.scale.y = 0.014
        plumb_marker.scale.z = 0.020
        plumb_marker.color = ColorRGBA(r=0.20, g=0.80, b=0.95, a=0.85)
        markers.append(plumb_marker)

        # 4. Floating TEXT_VIEW_FACING stability HUD badge
        margin_mm = poly.stability_margin_m * 1000.0
        pid_state = "ON" if self._controller.enabled else "OFF"
        text_marker = Marker()
        text_marker.header.stamp = stamp_msg
        text_marker.header.frame_id = self._base_frame_id
        text_marker.ns = "stability_hud"
        text_marker.id = 3
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = 0.0
        text_marker.pose.position.y = 0.0
        text_marker.pose.position.z = 0.16
        text_marker.pose.orientation.w = 1.0
        text_marker.scale.z = 0.032
        text_marker.color = color
        text_marker.text = (
            f"Margin: {margin_mm:.1f} mm | Stance: {poly.stance_count}/4 | PID: {pid_state}"
        )
        markers.append(text_marker)

        self._stability_markers_pub.publish(MarkerArray(markers=markers))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BalanceControllerNode()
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
