#!/usr/bin/env python3
"""ROS 2 100 Hz Foot Contact Monitor & Terrain-Adaptation Reflex Node for Dingo-X.

Implements Sections 5.2-5.6 of `docs/ARCHITECTURE_CONTRACT.md`:

Subscriptions:
  - `/quadruped/gz_contacts/{fl,fr,rl,rr}` (`ros_gz_interfaces/msg/Contacts`, SENSOR_DATA)
  - `/quadruped/gait_state` (`quadruped_interfaces/msg/GaitState`, STATE_PUB)
  - `/joint_states` (`sensor_msgs/msg/JointState`, SENSOR_DATA)
  - `/quadruped/balance_status` (`quadruped_interfaces/msg/BalanceStatus`, STATE_PUB)

Publisher:
  - `/quadruped/foot_contacts` (`quadruped_interfaces/msg/FootContacts`, STATE_PUB, 100 Hz)
"""

from __future__ import annotations

import math
from typing import List, Optional

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState

from quadruped_contact_monitor.contact_detector import ContactConfig, ContactDetector
from quadruped_interfaces.msg import BalanceStatus, FootContacts, GaitState
from quadruped_kinematics.leg_kinematics import (
    CANONICAL_JOINTS,
    LEG_NAMES,
    LegKinematics,
    RobotGeometry,
)


MAX_CONTROL_DT_S: float = 0.05
DEFAULT_CONTACT_TIMEOUT_S: float = 0.04
DEFAULT_NOMINAL_FORCE_N: float = 7.2


def _extract_contact_force_n(msg: Contacts, nominal_force_n: float) -> float:
    """Extract total normal force magnitude (N) from Gazebo Contacts wrenches if present."""
    if not msg.contacts:
        return 0.0

    total_force = 0.0
    for contact in msg.contacts:
        for jw in contact.wrenches:
            f1 = jw.body_1_wrench.force
            mag1 = math.sqrt(f1.x * f1.x + f1.y * f1.y + f1.z * f1.z)
            if math.isfinite(mag1) and mag1 > 0.0:
                total_force += mag1
                continue
            f2 = jw.body_2_wrench.force
            mag2 = math.sqrt(f2.x * f2.x + f2.y * f2.y + f2.z * f2.z)
            if math.isfinite(mag2) and mag2 > 0.0:
                total_force += mag2

    return total_force if total_force > 0.0 else nominal_force_n


class ContactMonitorNode(Node):
    """100 Hz Gazebo foot contact aggregator, debouncer, and reflex publisher."""

    def __init__(self) -> None:
        super().__init__("contact_monitor_node")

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

        self.declare_parameter("contact_monitor.force_threshold_n", 1.5)
        self.declare_parameter("contact_monitor.debounce_cycles", 2)
        self.declare_parameter("contact_monitor.early_phase_min", 0.55)
        self.declare_parameter("contact_monitor.late_phase_min", 0.16)
        self.declare_parameter("contact_monitor.late_phase_max", 0.72)
        self.declare_parameter("contact_monitor.max_stepdown_m", 0.045)
        self.declare_parameter("contact_monitor.stepdown_rate_mps", 0.18)
        self.declare_parameter("contact_monitor.decay_rate_mps", 0.25)
        self.declare_parameter("contact_monitor.contact_timeout_s", DEFAULT_CONTACT_TIMEOUT_S)
        self.declare_parameter("contact_monitor.nominal_contact_force_n", DEFAULT_NOMINAL_FORCE_N)

        self.declare_parameter("control_rate_hz", 100.0)
        self.declare_parameter("base_frame_id", "base_link")

        self._geometry = RobotGeometry(
            l_body_x=float(self.get_parameter("robot.l_body_x").value),
            w_body_y=float(self.get_parameter("robot.w_body_y").value),
            l1=float(self.get_parameter("robot.l1").value),
            l2=float(self.get_parameter("robot.l2").value),
            l3=float(self.get_parameter("robot.l3").value),
            r_foot=float(self.get_parameter("robot.r_foot").value),
            h_nom=float(self.get_parameter("robot.h_nom").value),
        )
        self._kinematics = LegKinematics(self._geometry)
        z_nom = -(self._geometry.h_nom - self._geometry.r_foot)

        detector_cfg = ContactConfig(
            force_threshold_n=float(self.get_parameter("contact_monitor.force_threshold_n").value),
            debounce_cycles=int(self.get_parameter("contact_monitor.debounce_cycles").value),
            early_phase_min=float(self.get_parameter("contact_monitor.early_phase_min").value),
            late_phase_min=float(self.get_parameter("contact_monitor.late_phase_min").value),
            late_phase_max=float(self.get_parameter("contact_monitor.late_phase_max").value),
            max_stepdown_m=float(self.get_parameter("contact_monitor.max_stepdown_m").value),
            stepdown_rate_mps=float(self.get_parameter("contact_monitor.stepdown_rate_mps").value),
            decay_rate_mps=float(self.get_parameter("contact_monitor.decay_rate_mps").value),
            z_nom=z_nom,
        )
        self._detector = ContactDetector(detector_cfg)

        contact_timeout_s = float(
            self.get_parameter("contact_monitor.contact_timeout_s").value
        )
        if not math.isfinite(contact_timeout_s) or contact_timeout_s <= 0.0:
            contact_timeout_s = DEFAULT_CONTACT_TIMEOUT_S
        self._contact_timeout_s: float = contact_timeout_s

        nominal_force_n = float(
            self.get_parameter("contact_monitor.nominal_contact_force_n").value
        )
        if not math.isfinite(nominal_force_n) or nominal_force_n <= 0.0:
            nominal_force_n = DEFAULT_NOMINAL_FORCE_N
        self._nominal_force_n: float = nominal_force_n

        control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        if not math.isfinite(control_rate_hz) or control_rate_hz <= 0.0:
            control_rate_hz = 100.0
        self._control_rate_hz: float = control_rate_hz
        self._base_frame_id: str = (
            str(self.get_parameter("base_frame_id").value) or "base_link"
        )

        # ------------------------------------------------------------------
        # 2. Internal runtime state (leg order: [fl, fr, rl, rr])
        # ------------------------------------------------------------------
        self._last_contact_time_s: List[Optional[float]] = [None, None, None, None]
        self._raw_force_n: np.ndarray = np.zeros(4, dtype=float)

        self._expected_stance: np.ndarray = np.ones(4, dtype=bool)
        self._leg_phase: np.ndarray = np.zeros(4, dtype=float)
        self._duty_factor: float = 1.0

        self._foot_z_body: np.ndarray = np.full(4, z_nom, dtype=float)
        self._reflex_enabled: bool = True

        self._last_tick_time_ns: Optional[int] = None

        # ------------------------------------------------------------------
        # 3. Contract Section 5.2 QoS profiles, subs, pub & 100 Hz timer
        # ------------------------------------------------------------------
        sensor_data_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        state_pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._gz_contact_subs = []
        for idx, leg in enumerate(LEG_NAMES):
            topic = f"/quadruped/gz_contacts/{leg}"
            sub = self.create_subscription(
                Contacts,
                topic,
                lambda msg, leg_idx=idx: self._gz_contact_cb(leg_idx, msg),
                sensor_data_qos,
            )
            self._gz_contact_subs.append(sub)

        self._gait_state_sub = self.create_subscription(
            GaitState,
            "/quadruped/gait_state",
            self._gait_state_cb,
            state_pub_qos,
        )
        self._joint_states_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_states_cb,
            sensor_data_qos,
        )
        self._balance_status_sub = self.create_subscription(
            BalanceStatus,
            "/quadruped/balance_status",
            self._balance_status_cb,
            state_pub_qos,
        )

        self._foot_contacts_pub = self.create_publisher(
            FootContacts,
            "/quadruped/foot_contacts",
            state_pub_qos,
        )

        self._timer = self.create_timer(1.0 / self._control_rate_hz, self._control_loop_cb)

        self.get_logger().info(
            f"contact_monitor_node started: rate={self._control_rate_hz:.1f} Hz, "
            f"timeout={self._contact_timeout_s:.3f} s, "
            f"force_thresh={detector_cfg.force_threshold_n:.2f} N, "
            f"debounce={detector_cfg.debounce_cycles}, "
            f"early_phase_min={detector_cfg.early_phase_min:.2f}, "
            f"late_phase_min={detector_cfg.late_phase_min:.2f}, "
            f"max_stepdown={detector_cfg.max_stepdown_m:.3f} m"
        )

    # ------------------------------------------------------------------
    # Subscription Callbacks
    # ------------------------------------------------------------------
    def _gz_contact_cb(self, leg_idx: int, msg: Contacts) -> None:
        """Record latest Gazebo contact freshness & normal force for leg `leg_idx`."""
        if len(msg.contacts) > 0:
            self._last_contact_time_s[leg_idx] = self.get_clock().now().nanoseconds * 1e-9
            self._raw_force_n[leg_idx] = _extract_contact_force_n(msg, self._nominal_force_n)
        else:
            self._last_contact_time_s[leg_idx] = None
            self._raw_force_n[leg_idx] = 0.0

    def _gait_state_cb(self, msg: GaitState) -> None:
        if len(msg.expected_stance) == 4:
            self._expected_stance = np.asarray([bool(v) for v in msg.expected_stance], dtype=bool)
        if len(msg.leg_phase) == 4:
            phases = np.asarray(msg.leg_phase, dtype=float)
            if np.all(np.isfinite(phases)):
                self._leg_phase = phases
        if math.isfinite(float(msg.duty_factor)):
            self._duty_factor = float(msg.duty_factor)

    def _joint_states_cb(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position) or len(msg.name) < len(CANONICAL_JOINTS):
            return
        joint_map = dict(zip(msg.name, msg.position))
        try:
            q_all = [float(joint_map[name]) for name in CANONICAL_JOINTS]
        except KeyError:
            return
        if not all(math.isfinite(v) for v in q_all):
            return

        for i in range(4):
            p_body = self._kinematics.foot_in_body_frame(q_all[3 * i : 3 * i + 3], i)
            if math.isfinite(float(p_body[2])):
                self._foot_z_body[i] = float(p_body[2])

    def _balance_status_cb(self, msg: BalanceStatus) -> None:
        self._reflex_enabled = bool(msg.contact_reflex_enabled)

    # ------------------------------------------------------------------
    # 100 Hz Control & Publication Loop
    # ------------------------------------------------------------------
    def _control_loop_cb(self) -> None:
        now_time = self.get_clock().now()
        now_ns = now_time.nanoseconds
        now_s = now_ns * 1e-9

        if self._last_tick_time_ns is None or now_ns < self._last_tick_time_ns:
            dt = 1.0 / self._control_rate_hz
        else:
            dt = max(0.0, min(MAX_CONTROL_DT_S, (now_ns - self._last_tick_time_ns) * 1e-9))
        self._last_tick_time_ns = now_ns

        # Evaluate freshness window (Gazebo Fortress stops publishing on liftoff)
        raw_contact = np.zeros(4, dtype=bool)
        normal_force = np.zeros(4, dtype=float)
        for i in range(4):
            last_t = self._last_contact_time_s[i]
            if last_t is not None:
                if now_s < last_t:
                    # Sim clock reset
                    self._last_contact_time_s[i] = None
                    self._raw_force_n[i] = 0.0
                elif (now_s - last_t) <= self._contact_timeout_s:
                    raw_contact[i] = True
                    normal_force[i] = float(self._raw_force_n[i])

        snap = self._detector.update(
            raw_contact_4=raw_contact,
            normal_force_4=normal_force,
            expected_stance_4=self._expected_stance,
            leg_phase_4=self._leg_phase,
            duty_factor=self._duty_factor,
            foot_z_body_4=self._foot_z_body,
            dt=dt,
            reflex_enabled=self._reflex_enabled,
        )

        msg = FootContacts()
        msg.header.stamp = now_time.to_msg()
        msg.header.frame_id = self._base_frame_id
        msg.in_contact = [bool(v) for v in snap.in_contact]
        msg.normal_force_n = [float(v) for v in snap.normal_force_n]
        msg.early_touchdown = [bool(v) for v in snap.early_touchdown]
        msg.late_touchdown = [bool(v) for v in snap.late_touchdown]
        msg.contact_z_estimate = [float(v) for v in snap.contact_z_estimate]
        self._foot_contacts_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ContactMonitorNode()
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
