#!/usr/bin/env python3
"""Phase 8 Live Gazebo Fortress IMU Attitude Estimation Validation Suite.

Launches `ros2 launch quadruped_bringup sim.launch.py world:=flat headless:=true`
in an isolated process group with guaranteed SIGTERM -> SIGKILL teardown in
`finally:`, and compares live `/quadruped/body_rpy` and `/imu/data_filtered`
against `/odom/ground_truth` across 3 deterministic stages:

  Stage 1: Static Level Stand (2.0 s sim)
           Asserts RMSE(roll) < 0.5 deg, RMSE(pitch) < 0.5 deg
  Stage 2: SE(3) Body Tilt via /quadruped/body_pose_cmd
           (+8.0 deg pitch for 2.0 s sim, then -8.0 deg roll for 2.0 s sim)
           Asserts RMSE(roll) < 1.0 deg, RMSE(pitch) < 1.0 deg
  Stage 3: Dynamic Trot Forward (MODE_TROT, vx = +0.16 m/s for 4.0 s sim)
           Asserts RMSE(roll) < 2.0 deg, RMSE(pitch) < 2.0 deg
           Logs accel-gating trigger percentage from raw IMU ||a|| / g

Outputs:
  - Machine-readable JSON report: docs/validation/phase8_imu_report.json
  - Clean 3-panel validation plot: docs/validation/phase8_imu_validation.png
      * Panel 1: Estimated vs. Ground Truth Roll & Pitch (deg)
      * Panel 2: Attitude Estimation Error (deg) with per-stage RMSE bands
      * Panel 3: Raw ||a|| / g showing accel-gating events outside [0.85, 1.15] g
"""

from __future__ import annotations

import argparse
import collections
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Non-interactive Matplotlib backend safe for headless CI / SSH
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")
SESSION_ENV_KEY = "DINGO_X_PHASE8_IMU_VAL_SESSION"

G_STANDARD = 9.80665
ACCEL_GATE_MIN_G = 0.85
ACCEL_GATE_MAX_G = 1.15

# Locked acceptance thresholds (degrees)
STAGE1_MAX_RMSE_DEG = 0.5
STAGE2_MAX_RMSE_DEG = 1.0
STAGE3_MAX_RMSE_DEG = 2.0

H_NOM_M = 0.215
H_TILT_M = 0.205
MODE_STAND = 0
MODE_TROT = 2


@dataclass
class CheckResult:
    name: str
    status: str  # "PASS", "FAIL", "SKIP"
    detail: str
    data: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "name": self.name,
            "status": self.status,
            "detail": self.detail,
        }
        if self.data:
            out["data"] = self.data
        return out


# =============================================================================
# Utility Helpers
# =============================================================================


def quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to REP-103 intrinsic Z-Y-X (roll, pitch, yaw) rad."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def wrap_angle_deg(angle_deg: np.ndarray) -> np.ndarray:
    """Wrap angular differences to (-180, 180] deg."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def find_pids_with_env_tag(tag_key: str, tag_val: str) -> List[int]:
    needle = f"{tag_key}={tag_val}".encode("utf-8")
    my_pid = os.getpid()
    found: List[int] = []
    proc_root = Path("/proc")
    if not proc_root.exists():
        return found
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == my_pid:
            continue
        try:
            if needle in (entry / "environ").read_bytes():
                found.append(pid)
        except OSError:
            continue
    return found


def terminate_process_trees(
    procs: Sequence[Tuple[Optional[subprocess.Popen], Optional[int]]],
    session_tag: str,
    sigterm_grace_s: float = 5.0,
) -> Dict[str, Any]:
    """Guaranteed SIGTERM -> SIGKILL teardown of all launched process groups & descendants."""
    info: Dict[str, Any] = {
        "pgids": [pg for _, pg in procs if pg is not None],
        "sigterm_sent": False,
        "sigkill_sent": False,
        "lingering_pids_after_kill": [],
    }

    for _, pgid in procs:
        if pgid is not None:
            try:
                os.killpg(pgid, signal.SIGTERM)
                info["sigterm_sent"] = True
            except OSError:
                pass

    for pid in find_pids_with_env_tag(SESSION_ENV_KEY, session_tag):
        try:
            os.kill(pid, signal.SIGTERM)
            info["sigterm_sent"] = True
        except OSError:
            pass

    deadline = time.monotonic() + sigterm_grace_s
    while time.monotonic() < deadline:
        all_done = all((p is None or p.poll() is not None) for p, _ in procs)
        tagged = find_pids_with_env_tag(SESSION_ENV_KEY, session_tag)
        if all_done and not tagged:
            break
        time.sleep(0.15)

    still_alive = any((p is not None and p.poll() is None) for p, _ in procs) or bool(
        find_pids_with_env_tag(SESSION_ENV_KEY, session_tag)
    )
    if still_alive:
        for _, pgid in procs:
            if pgid is not None:
                try:
                    os.killpg(pgid, signal.SIGKILL)
                    info["sigkill_sent"] = True
                except OSError:
                    pass
        for pid in find_pids_with_env_tag(SESSION_ENV_KEY, session_tag):
            try:
                os.kill(pid, signal.SIGKILL)
                info["sigkill_sent"] = True
            except OSError:
                pass
        time.sleep(0.3)

    for proc, _ in procs:
        if proc is not None:
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    proc.kill()
                    proc.wait(timeout=2.0)
                except Exception:
                    pass
            if proc.stdout is not None:
                try:
                    proc.stdout.close()
                except Exception:
                    pass

    info["lingering_pids_after_kill"] = find_pids_with_env_tag(SESSION_ENV_KEY, session_tag)
    return info


# =============================================================================
# ROS 2 Live IMU Validation Node
# =============================================================================


def build_imu_validator_node_class():
    """Lazily import ROS 2 modules so the script can be syntax-checked anywhere."""
    from geometry_msgs.msg import Twist, Vector3Stamped
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import BodyPoseCmd
    from quadruped_interfaces.srv import SetGait
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu

    sensor_data_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    clock_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    state_pub_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    control_cmd_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    class Phase8ImuValidatorNode(Node):
        def __init__(self) -> None:
            super().__init__(
                "phase8_imu_validator",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.latest_clock_sec: Optional[float] = None
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/odom/ground_truth": 0,
                "/quadruped/body_rpy": 0,
                "/imu/data_filtered": 0,
                "/imu/data_raw": 0,
            }

            # Histories: (t_sim, roll_rad, pitch_rad, yaw_rad)
            self.gt_history: List[Tuple[float, float, float, float]] = []
            self.rpy_history: List[Tuple[float, float, float, float]] = []
            self.filt_history: List[Tuple[float, float, float, float]] = []
            # Raw IMU norm history: (t_sim, accel_norm_g, accel_gated)
            self.raw_accel_history: List[Tuple[float, float, bool]] = []

            self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(
                Vector3Stamped, "/quadruped/body_rpy", self._on_body_rpy, state_pub_qos
            )
            self.create_subscription(
                Imu, "/imu/data_filtered", self._on_imu_filtered, state_pub_qos
            )
            self.create_subscription(Imu, "/imu/data_raw", self._on_imu_raw, sensor_data_qos)

            self.pose_pub = self.create_publisher(
                BodyPoseCmd, "/quadruped/body_pose_cmd", control_cmd_qos
            )
            self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", control_cmd_qos)
            self.set_gait_client = self.create_client(SetGait, "/quadruped/set_gait")

        def _stamp_or_clock(self, stamp: Any) -> float:
            if self.latest_clock_sec is not None:
                return self.latest_clock_sec
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9

        def _on_clock(self, msg: Clock) -> None:
            self.latest_clock_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.rx_counts["/clock"] += 1

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            q = msg.pose.pose.orientation
            roll, pitch, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
            self.gt_history.append((t_sim, roll, pitch, yaw))

        def _on_body_rpy(self, msg: Vector3Stamped) -> None:
            self.rx_counts["/quadruped/body_rpy"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            v = msg.vector
            self.rpy_history.append((t_sim, float(v.x), float(v.y), float(v.z)))

        def _on_imu_filtered(self, msg: Imu) -> None:
            self.rx_counts["/imu/data_filtered"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            q = msg.orientation
            roll, pitch, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
            self.filt_history.append((t_sim, roll, pitch, yaw))

        def _on_imu_raw(self, msg: Imu) -> None:
            self.rx_counts["/imu/data_raw"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            a = msg.linear_acceleration
            norm_g = math.sqrt(float(a.x) ** 2 + float(a.y) ** 2 + float(a.z) ** 2) / G_STANDARD
            gated = not (ACCEL_GATE_MIN_G <= norm_g <= ACCEL_GATE_MAX_G)
            self.raw_accel_history.append((t_sim, norm_g, gated))

        def ready(self) -> bool:
            return (
                self.latest_clock_sec is not None
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/quadruped/body_rpy"] > 0
                and self.rx_counts["/imu/data_filtered"] > 0
                and self.rx_counts["/imu/data_raw"] > 0
                and self.set_gait_client.service_is_ready()
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            for topic in (
                "/odom/ground_truth",
                "/quadruped/body_rpy",
                "/imu/data_filtered",
                "/imu/data_raw",
            ):
                if self.rx_counts[topic] <= 0:
                    out.append(topic)
            if not self.set_gait_client.service_is_ready():
                out.append("/quadruped/set_gait service")
            return out

        def publish_pose(
            self,
            z_height_m: float = H_NOM_M,
            roll_rad: float = 0.0,
            pitch_rad: float = 0.0,
            yaw_rad: float = 0.0,
            x_offset_m: float = 0.0,
            y_offset_m: float = 0.0,
        ) -> None:
            msg = BodyPoseCmd()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.x_offset = float(x_offset_m)
            msg.y_offset = float(y_offset_m)
            msg.z_height = float(z_height_m)
            msg.roll = float(roll_rad)
            msg.pitch = float(pitch_rad)
            msg.yaw = float(yaw_rad)
            self.pose_pub.publish(msg)

        def publish_cmd_vel(self, vx: float, vy: float = 0.0, wz: float = 0.0) -> None:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.angular.z = float(wz)
            self.cmd_vel_pub.publish(msg)

        def call_set_gait(
            self,
            executor: Any,
            mode: int,
            frequency_hz: float = 0.0,
            step_height_m: float = 0.0,
            timeout_wall_s: float = 10.0,
        ) -> Tuple[bool, str]:
            req = SetGait.Request()
            req.mode = int(mode)
            req.frequency_hz = float(frequency_hz)
            req.step_height_m = float(step_height_m)
            fut = self.set_gait_client.call_async(req)
            t0 = time.monotonic()
            while not fut.done():
                if (time.monotonic() - t0) > timeout_wall_s:
                    return False, f"Timed out calling /quadruped/set_gait(mode={mode})"
                executor.spin_once(timeout_sec=0.02)
            resp = fut.result()
            if resp is None:
                return False, "Service call returned None"
            return bool(resp.success), str(resp.message)

    return Phase8ImuValidatorNode


# =============================================================================
# Alignment, Metrics & 3-Panel Visualization
# =============================================================================


def _compute_stage_metrics(
    gt_history: Sequence[Tuple[float, float, float, float]],
    est_history: Sequence[Tuple[float, float, float, float]],
    raw_accel_history: Sequence[Tuple[float, float, bool]],
    t_start: float,
    t_end: float,
) -> Dict[str, Any]:
    """Compute time-aligned roll/pitch RMSE, max error, and accel-gating % over [t_start, t_end]."""
    gt_arr = np.array(gt_history, dtype=float)
    est_win = np.array(
        [s for s in est_history if t_start <= s[0] <= t_end],
        dtype=float,
    )
    raw_win = [s for s in raw_accel_history if t_start <= s[0] <= t_end]

    if gt_arr.shape[0] < 2 or est_win.shape[0] < 5:
        return {
            "sample_count": int(est_win.shape[0]),
            "raw_sample_count": len(raw_win),
            "valid": False,
        }

    # Ensure monotonic GT timestamps for np.interp
    order = np.argsort(gt_arr[:, 0])
    t_gt = gt_arr[order, 0]
    r_gt_deg = np.degrees(gt_arr[order, 1])
    p_gt_deg = np.degrees(gt_arr[order, 2])

    t_est = est_win[:, 0]
    r_est_deg = np.degrees(est_win[:, 1])
    p_est_deg = np.degrees(est_win[:, 2])

    r_gt_interp = np.interp(t_est, t_gt, r_gt_deg)
    p_gt_interp = np.interp(t_est, t_gt, p_gt_deg)

    err_r = wrap_angle_deg(r_est_deg - r_gt_interp)
    err_p = wrap_angle_deg(p_est_deg - p_gt_interp)

    rmse_r = float(np.sqrt(np.mean(err_r ** 2)))
    rmse_p = float(np.sqrt(np.mean(err_p ** 2)))
    max_r = float(np.max(np.abs(err_r)))
    max_p = float(np.max(np.abs(err_p)))

    if raw_win:
        norms = np.array([s[1] for s in raw_win], dtype=float)
        gated_flags = np.array([s[2] for s in raw_win], dtype=bool)
        gated_pct = float(100.0 * np.mean(gated_flags))
        peak_norm_g = float(np.max(norms))
        min_norm_g = float(np.min(norms))
    else:
        gated_pct = 0.0
        peak_norm_g = 1.0
        min_norm_g = 1.0

    return {
        "valid": True,
        "sample_count": int(est_win.shape[0]),
        "raw_sample_count": len(raw_win),
        "rmse_roll_deg": round(rmse_r, 4),
        "rmse_pitch_deg": round(rmse_p, 4),
        "max_abs_err_roll_deg": round(max_r, 4),
        "max_abs_err_pitch_deg": round(max_p, 4),
        "accel_gated_pct": round(gated_pct, 2),
        "raw_accel_min_g": round(min_norm_g, 4),
        "raw_accel_peak_g": round(peak_norm_g, 4),
    }


def generate_phase8_imu_plot(
    gt_history: Sequence[Tuple[float, float, float, float]],
    rpy_history: Sequence[Tuple[float, float, float, float]],
    raw_accel_history: Sequence[Tuple[float, float, bool]],
    stage_windows: Sequence[Dict[str, Any]],
    plot_path: Path,
) -> None:
    """Generate clean 3-panel Phase 8 IMU validation plot."""
    if not gt_history or not rpy_history or not stage_windows:
        return

    plot_path.parent.mkdir(parents=True, exist_ok=True)
    t_zero = float(stage_windows[0]["t_start_sim"])
    t_end = float(stage_windows[-1]["t_end_sim"])

    gt_arr = np.array([s for s in gt_history if t_zero - 0.3 <= s[0] <= t_end + 0.3], dtype=float)
    est_arr = np.array([s for s in rpy_history if t_zero - 0.3 <= s[0] <= t_end + 0.3], dtype=float)
    raw_arr = [s for s in raw_accel_history if t_zero - 0.3 <= s[0] <= t_end + 0.3]

    if gt_arr.shape[0] < 2 or est_arr.shape[0] < 2:
        return

    order = np.argsort(gt_arr[:, 0])
    t_gt = gt_arr[order, 0]
    r_gt_deg = np.degrees(gt_arr[order, 1])
    p_gt_deg = np.degrees(gt_arr[order, 2])

    t_est = est_arr[:, 0]
    r_est_deg = np.degrees(est_arr[:, 1])
    p_est_deg = np.degrees(est_arr[:, 2])

    r_gt_at_est = np.interp(t_est, t_gt, r_gt_deg)
    p_gt_at_est = np.interp(t_est, t_gt, p_gt_deg)
    err_r = wrap_angle_deg(r_est_deg - r_gt_at_est)
    err_p = wrap_angle_deg(p_est_deg - p_gt_at_est)

    t_gt_rel = t_gt - t_zero
    t_est_rel = t_est - t_zero

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(13.5, 10.2), dpi=170, sharex=True)
    fig.patch.set_facecolor("#FFFFFF")

    stage_colors = ("#E7F5FF", "#FFF4E6", "#EBFBEE")

    def _shade_stages(ax: Any, add_header: bool = False) -> None:
        for idx, win in enumerate(stage_windows):
            t0 = float(win["t_start_sim"]) - t_zero
            t1 = float(win["t_end_sim"]) - t_zero
            ax.axvspan(t0, t1, color=stage_colors[idx % len(stage_colors)], alpha=0.55, zorder=0)
            ax.axvline(t0, color="#868E96", ls=":", lw=1.0, zorder=1)
            if add_header:
                ax.text(
                    0.5 * (t0 + t1),
                    0.96,
                    win["short_label"],
                    transform=ax.get_xaxis_transform(),
                    ha="center",
                    va="top",
                    fontsize=8.2,
                    fontweight="bold",
                    color="#212529",
                    bbox=dict(boxstyle="round,pad=0.22", fc="#FFFFFF", ec="#CED4DA", alpha=0.90),
                )

    # ------------------------------------------------------------------
    # Panel 1: Estimated vs. Ground Truth Roll & Pitch
    # ------------------------------------------------------------------
    _shade_stages(ax1, add_header=True)
    ax1.plot(t_gt_rel, r_gt_deg, color="#1971C2", lw=2.2, alpha=0.85, label="GT Roll (/odom/ground_truth)")
    ax1.plot(t_est_rel, r_est_deg, color="#74C0FC", lw=1.6, ls="--", label="Est Roll (/quadruped/body_rpy)")
    ax1.plot(t_gt_rel, p_gt_deg, color="#D9480F", lw=2.2, alpha=0.85, label="GT Pitch (/odom/ground_truth)")
    ax1.plot(t_est_rel, p_est_deg, color="#FFA94D", lw=1.6, ls="--", label="Est Pitch (/quadruped/body_rpy)")
    ax1.axhline(0.0, color="#ADB5BD", ls="-", lw=0.8, alpha=0.7)
    ax1.set_ylabel("Attitude Angle (deg)", fontsize=9.5, fontweight="bold")
    ax1.set_title("1. Estimated vs. Ground Truth Roll & Pitch Attitude", fontsize=10.8, fontweight="bold", pad=6)
    ax1.grid(True, ls=":", alpha=0.55)
    ax1.legend(loc="lower left", fontsize=8.0, ncol=2, framealpha=0.95)

    # ------------------------------------------------------------------
    # Panel 2: Attitude Estimation Error with Per-Stage RMSE Bands
    # ------------------------------------------------------------------
    _shade_stages(ax2, add_header=False)
    for win in stage_windows:
        t0 = float(win["t_start_sim"]) - t_zero
        t1 = float(win["t_end_sim"]) - t_zero
        lim = float(win["rmse_limit_deg"])
        ax2.fill_between([t0, t1], [-lim, -lim], [lim, lim], color="#D3F9D8", alpha=0.40, zorder=1)
        ax2.plot([t0, t1], [lim, lim], color="#2B8A3E", ls="--", lw=1.1, zorder=2)
        ax2.plot([t0, t1], [-lim, -lim], color="#2B8A3E", ls="--", lw=1.1, zorder=2)
        ax2.text(
            0.5 * (t0 + t1),
            lim + 0.12,
            f"RMSE R={win['rmse_roll_deg']:.2f}° / P={win['rmse_pitch_deg']:.2f}° (lim {lim:.1f}°)",
            ha="center",
            va="bottom",
            fontsize=7.6,
            fontweight="bold",
            color="#2B8A3E",
            bbox=dict(boxstyle="round,pad=0.16", fc="#FFFFFF", ec="#B2F2BB", alpha=0.90),
        )

    ax2.plot(t_est_rel, err_r, color="#1971C2", lw=1.6, label="Roll Error (Est - GT)")
    ax2.plot(t_est_rel, err_p, color="#D9480F", lw=1.6, label="Pitch Error (Est - GT)")
    ax2.axhline(0.0, color="#495057", ls="-", lw=0.8, alpha=0.7)
    ax2.set_ylabel("Attitude Error (deg)", fontsize=9.5, fontweight="bold")
    ax2.set_title("2. Attitude Estimation Error with Per-Stage RMSE Threshold Bands", fontsize=10.8, fontweight="bold", pad=6)
    ax2.grid(True, ls=":", alpha=0.55)
    ax2.legend(loc="lower left", fontsize=8.0, ncol=2, framealpha=0.95)

    # ------------------------------------------------------------------
    # Panel 3: Raw ||a|| / g and Accel-Gating Events
    # ------------------------------------------------------------------
    _shade_stages(ax3, add_header=False)
    ax3.axhspan(ACCEL_GATE_MIN_G, ACCEL_GATE_MAX_G, color="#D3F9D8", alpha=0.45, zorder=1, label="Ungated Window [0.85, 1.15] g")
    ax3.axhline(1.0, color="#2B8A3E", ls=":", lw=1.0, zorder=2)
    ax3.axhline(ACCEL_GATE_MIN_G, color="#2B8A3E", ls="--", lw=1.1, zorder=2)
    ax3.axhline(ACCEL_GATE_MAX_G, color="#2B8A3E", ls="--", lw=1.1, zorder=2)

    if raw_arr:
        t_raw = np.array([s[0] - t_zero for s in raw_arr], dtype=float)
        norms = np.array([s[1] for s in raw_arr], dtype=float)
        gated = np.array([s[2] for s in raw_arr], dtype=bool)
        ax3.plot(t_raw, norms, color="#495057", lw=1.1, alpha=0.85, label="Raw ||a|| / g (/imu/data_raw)")
        if np.any(gated):
            ax3.scatter(
                t_raw[gated],
                norms[gated],
                color="#E03131",
                s=14,
                zorder=5,
                label="Accel-Gated Sample (gyro-only)",
            )

    for win in stage_windows:
        t0 = float(win["t_start_sim"]) - t_zero
        t1 = float(win["t_end_sim"]) - t_zero
        ax3.text(
            0.5 * (t0 + t1),
            0.94,
            f"Gated: {win['accel_gated_pct']:.1f}%",
            transform=ax3.get_xaxis_transform(),
            ha="center",
            va="top",
            fontsize=7.8,
            fontweight="bold",
            color="#C92A2A",
            bbox=dict(boxstyle="round,pad=0.16", fc="#FFF5F5", ec="#FFC9C9", alpha=0.92),
        )

    ax3.set_xlabel("Elapsed Sim Time (s)", fontsize=9.5, fontweight="bold")
    ax3.set_ylabel("Specific Force ||a|| / g", fontsize=9.5, fontweight="bold")
    ax3.set_title("3. Raw Accelerometer Magnitude & Acceleration-Rejection Gating Events", fontsize=10.8, fontweight="bold", pad=6)
    ax3.set_xlim(0.0, max(0.5, t_end - t_zero))
    ax3.grid(True, ls=":", alpha=0.55)
    ax3.legend(loc="lower left", fontsize=8.0, ncol=3, framealpha=0.95)

    fig.suptitle(
        "Dingo-X Phase 8 — Live Gazebo Fortress IMU Attitude Estimation Validation",
        fontsize=13.0,
        fontweight="bold",
        y=0.985,
    )
    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.96])
    plt.savefig(plot_path)
    plt.close(fig)


# =============================================================================
# Main Live Gazebo Validation Runner
# =============================================================================


def _spin_for_sim_duration(
    node: Any,
    executor: Any,
    duration_sim_s: float,
    wall_timeout_s: float,
    on_tick: Optional[Any] = None,
    tick_period_wall_s: float = 0.04,
) -> Tuple[float, float]:
    """Advance simulation by `duration_sim_s`, calling `on_tick(elapsed_sim)` periodically."""
    t_sim0 = float(node.latest_clock_sec)
    t_wall0 = time.monotonic()
    last_tick = 0.0
    while True:
        executor.spin_once(timeout_sec=0.02)
        now_wall = time.monotonic()
        now_sim = float(node.latest_clock_sec)
        elapsed_sim = now_sim - t_sim0

        if (now_wall - t_wall0) > wall_timeout_s:
            raise TimeoutError(
                f"Wall timeout ({wall_timeout_s:.1f}s) while waiting for {duration_sim_s:.2f}s sim "
                f"(reached {elapsed_sim:.2f}s sim)"
            )

        if on_tick is not None and (now_wall - last_tick) >= tick_period_wall_s:
            on_tick(elapsed_sim)
            last_tick = now_wall

        if elapsed_sim >= duration_sim_s:
            return t_sim0, now_sim


def run_live_imu_validation(
    workspace: Path,
    plot_path: Path,
    wait_timeout_s: float = 45.0,
    stage_wall_timeout_s: float = 90.0,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Launch `sim.launch.py` headless and run the 3-stage IMU validation."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    results: List[CheckResult] = []
    diag: Dict[str, Any] = {}
    session_tag = uuid.uuid4().hex[:12]

    sim_cmd = [
        "ros2", "launch", "quadruped_bringup", "sim.launch.py",
        "world:=flat", "headless:=true",
    ]
    diag["sim_launch_cmd"] = sim_cmd

    env = os.environ.copy()
    env[SESSION_ENV_KEY] = session_tag

    sim_proc: Optional[subprocess.Popen] = None
    sim_pgid: Optional[int] = None
    sim_logs: Deque[str] = collections.deque(maxlen=180)

    def _drain(proc: subprocess.Popen, buf: Deque[str]) -> None:
        if proc.stdout is None:
            return
        try:
            for line in proc.stdout:
                buf.append(line.rstrip("\n"))
        except Exception:
            pass

    node = None
    executor = None
    rclpy_inited = False
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(_signum, _frame):
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _handle_sigterm)

    try:
        print(f"[Phase 8] Launching Gazebo + Control Stack: {' '.join(sim_cmd)}")
        sim_proc = subprocess.Popen(
            sim_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=env,
        )
        sim_pgid = os.getpgid(sim_proc.pid)
        threading.Thread(target=_drain, args=(sim_proc, sim_logs), daemon=True).start()

        NodeCls = build_imu_validator_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        node = NodeCls()
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        # Wait for all topics & services to come online
        t_wait0 = time.monotonic()
        while (time.monotonic() - t_wait0) < wait_timeout_s:
            if sim_proc.poll() is not None:
                raise RuntimeError(f"sim.launch.py exited prematurely (rc={sim_proc.returncode})")
            executor.spin_once(timeout_sec=0.05)
            if node.ready():
                break

        if not node.ready():
            missing = node.missing()
            results.append(
                CheckResult(
                    "startup_topics",
                    "FAIL",
                    f"Timed out after {wait_timeout_s:.1f}s waiting for: {missing}",
                    {"missing": missing, "rx_counts": dict(node.rx_counts)},
                )
            )
            diag["sim_log_tail"] = list(sim_logs)[-50:]
            return False, results, diag

        print(
            f"[Phase 8] All IMU & Gazebo topics live in {time.monotonic() - t_wait0:.1f}s "
            f"(sim_t={node.latest_clock_sec:.2f}s). Settling 1.0 s before Stage 1..."
        )

        # Initial 1.0 s sim settle at neutral stand
        ok_gait, msg_gait = node.call_set_gait(executor, MODE_STAND)
        if not ok_gait:
            print(f"  [WARN] SetGait(STAND) returned: {msg_gait}")
        _spin_for_sim_duration(
            node, executor, 1.0, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_pose(z_height_m=H_NOM_M, roll_rad=0.0, pitch_rad=0.0),
        )

        stage_windows: List[Dict[str, Any]] = []

        # ------------------------------------------------------------------
        # Stage 1: Static Level Stand (2.0 s sim)
        # ------------------------------------------------------------------
        print("[Phase 8] Stage 1: Static Level Stand (2.0 s sim)...")
        s1_t0, s1_t1 = _spin_for_sim_duration(
            node, executor, 2.0, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_pose(z_height_m=H_NOM_M, roll_rad=0.0, pitch_rad=0.0),
        )
        m1_rpy = _compute_stage_metrics(node.gt_history, node.rpy_history, node.raw_accel_history, s1_t0, s1_t1)
        m1_filt = _compute_stage_metrics(node.gt_history, node.filt_history, node.raw_accel_history, s1_t0, s1_t1)
        s1_ok = (
            m1_rpy.get("valid", False)
            and m1_filt.get("valid", False)
            and m1_rpy["rmse_roll_deg"] < STAGE1_MAX_RMSE_DEG
            and m1_rpy["rmse_pitch_deg"] < STAGE1_MAX_RMSE_DEG
            and m1_filt["rmse_roll_deg"] < STAGE1_MAX_RMSE_DEG
            and m1_filt["rmse_pitch_deg"] < STAGE1_MAX_RMSE_DEG
        )
        s1_detail = (
            f"Static Stand (2.0 s): body_rpy RMSE R={m1_rpy.get('rmse_roll_deg')}° / "
            f"P={m1_rpy.get('rmse_pitch_deg')}°, imu_filtered RMSE R={m1_filt.get('rmse_roll_deg')}° / "
            f"P={m1_filt.get('rmse_pitch_deg')}° (lim < {STAGE1_MAX_RMSE_DEG}°), "
            f"gated={m1_rpy.get('accel_gated_pct')}%"
        )
        results.append(
            CheckResult(
                "stage_1_static_stand",
                "PASS" if s1_ok else "FAIL",
                s1_detail,
                {"body_rpy": m1_rpy, "imu_filtered": m1_filt, "t_start_sim": s1_t0, "t_end_sim": s1_t1},
            )
        )
        stage_windows.append(
            {
                "stage_id": "stage_1_static_stand",
                "short_label": "Stage 1: Static Stand (2.0 s)",
                "t_start_sim": s1_t0,
                "t_end_sim": s1_t1,
                "rmse_limit_deg": STAGE1_MAX_RMSE_DEG,
                "rmse_roll_deg": m1_rpy.get("rmse_roll_deg", 0.0),
                "rmse_pitch_deg": m1_rpy.get("rmse_pitch_deg", 0.0),
                "accel_gated_pct": m1_rpy.get("accel_gated_pct", 0.0),
            }
        )
        print(f"  [{'PASS' if s1_ok else 'FAIL'}] {s1_detail}")

        # ------------------------------------------------------------------
        # Stage 2: SE(3) Body Tilt (+8 deg pitch 2.0 s, then -8 deg roll 2.0 s)
        # ------------------------------------------------------------------
        print("[Phase 8] Stage 2: SE(3) Body Tilt (+8° pitch 2.0 s, then -8° roll 2.0 s)...")
        pitch_tgt = math.radians(+8.0)
        roll_tgt = math.radians(-8.0)
        ramp_s = 0.30

        def _tick_pitch(el: float) -> None:
            a = min(1.0, max(0.0, el / ramp_s))
            node.publish_pose(
                z_height_m=H_NOM_M + a * (H_TILT_M - H_NOM_M),
                roll_rad=0.0,
                pitch_rad=a * pitch_tgt,
            )

        s2a_t0, _ = _spin_for_sim_duration(node, executor, 2.0, stage_wall_timeout_s, on_tick=_tick_pitch)

        def _tick_roll(el: float) -> None:
            a = min(1.0, max(0.0, el / ramp_s))
            node.publish_pose(
                z_height_m=H_TILT_M,
                roll_rad=a * roll_tgt,
                pitch_rad=(1.0 - a) * pitch_tgt,
            )

        _, s2b_t1 = _spin_for_sim_duration(node, executor, 2.0, stage_wall_timeout_s, on_tick=_tick_roll)

        m2_rpy = _compute_stage_metrics(node.gt_history, node.rpy_history, node.raw_accel_history, s2a_t0, s2b_t1)
        m2_filt = _compute_stage_metrics(node.gt_history, node.filt_history, node.raw_accel_history, s2a_t0, s2b_t1)
        s2_ok = (
            m2_rpy.get("valid", False)
            and m2_filt.get("valid", False)
            and m2_rpy["rmse_roll_deg"] < STAGE2_MAX_RMSE_DEG
            and m2_rpy["rmse_pitch_deg"] < STAGE2_MAX_RMSE_DEG
            and m2_filt["rmse_roll_deg"] < STAGE2_MAX_RMSE_DEG
            and m2_filt["rmse_pitch_deg"] < STAGE2_MAX_RMSE_DEG
        )
        s2_detail = (
            f"SE(3) Tilt (+8° P / -8° R, 4.0 s): body_rpy RMSE R={m2_rpy.get('rmse_roll_deg')}° / "
            f"P={m2_rpy.get('rmse_pitch_deg')}°, imu_filtered RMSE R={m2_filt.get('rmse_roll_deg')}° / "
            f"P={m2_filt.get('rmse_pitch_deg')}° (lim < {STAGE2_MAX_RMSE_DEG}°), "
            f"gated={m2_rpy.get('accel_gated_pct')}%"
        )
        results.append(
            CheckResult(
                "stage_2_se3_tilt",
                "PASS" if s2_ok else "FAIL",
                s2_detail,
                {"body_rpy": m2_rpy, "imu_filtered": m2_filt, "t_start_sim": s2a_t0, "t_end_sim": s2b_t1},
            )
        )
        stage_windows.append(
            {
                "stage_id": "stage_2_se3_tilt",
                "short_label": "Stage 2: SE(3) Tilt (+8° P, -8° R)",
                "t_start_sim": s2a_t0,
                "t_end_sim": s2b_t1,
                "rmse_limit_deg": STAGE2_MAX_RMSE_DEG,
                "rmse_roll_deg": m2_rpy.get("rmse_roll_deg", 0.0),
                "rmse_pitch_deg": m2_rpy.get("rmse_pitch_deg", 0.0),
                "accel_gated_pct": m2_rpy.get("accel_gated_pct", 0.0),
            }
        )
        print(f"  [{'PASS' if s2_ok else 'FAIL'}] {s2_detail}")

        # Smoothly return torso to neutral level stand before trotting
        def _tick_return(el: float) -> None:
            a = min(1.0, max(0.0, el / 0.35))
            node.publish_pose(
                z_height_m=H_TILT_M + a * (H_NOM_M - H_TILT_M),
                roll_rad=(1.0 - a) * roll_tgt,
                pitch_rad=0.0,
            )

        _spin_for_sim_duration(node, executor, 0.6, stage_wall_timeout_s, on_tick=_tick_return)

        # ------------------------------------------------------------------
        # Stage 3: Dynamic Trot Forward (MODE_TROT, vx = +0.16 m/s for 4.0 s)
        # ------------------------------------------------------------------
        print("[Phase 8] Stage 3: Dynamic Trot Forward (MODE_TROT, vx = +0.16 m/s, 4.0 s sim)...")
        ok_trot, msg_trot = node.call_set_gait(executor, MODE_TROT)
        if not ok_trot:
            raise RuntimeError(f"Failed to enter MODE_TROT: {msg_trot}")

        def _tick_trot(_el: float) -> None:
            node.publish_pose(z_height_m=H_NOM_M, roll_rad=0.0, pitch_rad=0.0)
            node.publish_cmd_vel(vx=0.16, vy=0.0, wz=0.0)

        s3_t0, s3_t1 = _spin_for_sim_duration(node, executor, 4.0, stage_wall_timeout_s, on_tick=_tick_trot)

        # Stop robot cleanly
        node.publish_cmd_vel(vx=0.0, vy=0.0, wz=0.0)
        node.call_set_gait(executor, MODE_STAND)

        m3_rpy = _compute_stage_metrics(node.gt_history, node.rpy_history, node.raw_accel_history, s3_t0, s3_t1)
        m3_filt = _compute_stage_metrics(node.gt_history, node.filt_history, node.raw_accel_history, s3_t0, s3_t1)
        s3_ok = (
            m3_rpy.get("valid", False)
            and m3_filt.get("valid", False)
            and m3_rpy["rmse_roll_deg"] < STAGE3_MAX_RMSE_DEG
            and m3_rpy["rmse_pitch_deg"] < STAGE3_MAX_RMSE_DEG
            and m3_filt["rmse_roll_deg"] < STAGE3_MAX_RMSE_DEG
            and m3_filt["rmse_pitch_deg"] < STAGE3_MAX_RMSE_DEG
        )
        s3_detail = (
            f"Dynamic Trot (vx=+0.16 m/s, 4.0 s): body_rpy RMSE R={m3_rpy.get('rmse_roll_deg')}° / "
            f"P={m3_rpy.get('rmse_pitch_deg')}°, imu_filtered RMSE R={m3_filt.get('rmse_roll_deg')}° / "
            f"P={m3_filt.get('rmse_pitch_deg')}° (lim < {STAGE3_MAX_RMSE_DEG}°), "
            f"accel_gated={m3_rpy.get('accel_gated_pct')}% (peak {m3_rpy.get('raw_accel_peak_g')} g)"
        )
        results.append(
            CheckResult(
                "stage_3_dynamic_trot",
                "PASS" if s3_ok else "FAIL",
                s3_detail,
                {"body_rpy": m3_rpy, "imu_filtered": m3_filt, "t_start_sim": s3_t0, "t_end_sim": s3_t1},
            )
        )
        stage_windows.append(
            {
                "stage_id": "stage_3_dynamic_trot",
                "short_label": "Stage 3: Dynamic Trot (vx=+0.16 m/s, 4.0 s)",
                "t_start_sim": s3_t0,
                "t_end_sim": s3_t1,
                "rmse_limit_deg": STAGE3_MAX_RMSE_DEG,
                "rmse_roll_deg": m3_rpy.get("rmse_roll_deg", 0.0),
                "rmse_pitch_deg": m3_rpy.get("rmse_pitch_deg", 0.0),
                "accel_gated_pct": m3_rpy.get("accel_gated_pct", 0.0),
            }
        )
        print(f"  [{'PASS' if s3_ok else 'FAIL'}] {s3_detail}")

        # Generate 3-panel plot
        generate_phase8_imu_plot(
            node.gt_history,
            node.rpy_history,
            node.raw_accel_history,
            stage_windows,
            plot_path,
        )
        print(f"[Phase 8] Saved 3-panel IMU validation figure: {plot_path}")

        diag["stage_windows"] = stage_windows
        diag["rx_counts"] = dict(node.rx_counts)
        diag["plot_path"] = str(plot_path)
        all_ok = bool(results) and all(r.status == "PASS" for r in results)
        if not all_ok:
            diag["sim_log_tail"] = list(sim_logs)[-50:]
        return all_ok, results, diag

    except Exception as exc:
        results.append(CheckResult("live_imu_exception", "FAIL", str(exc)))
        diag["sim_log_tail"] = list(sim_logs)[-50:]
        return False, results, diag

    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        if executor is not None and node is not None:
            try:
                executor.remove_node(node)
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy_inited:
            try:
                rclpy.shutdown()
            except Exception:
                pass
        cleanup = terminate_process_trees([(sim_proc, sim_pgid)], session_tag)
        diag["process_cleanup"] = cleanup
        print(
            f"[Phase 8] Cleanup complete (pgids={cleanup['pgids']}, sigterm={cleanup['sigterm_sent']}, "
            f"sigkill={cleanup['sigkill_sent']}, lingering={cleanup['lingering_pids_after_kill']})"
        )


# =============================================================================
# CLI Entrypoint
# =============================================================================


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Phase 8 Live Gazebo Fortress IMU Attitude Estimation Validator"
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=DEFAULT_WORKSPACE,
        help="Path to adaptive_quadruped_ws",
    )
    parser.add_argument(
        "--plot-path",
        type=Path,
        default=None,
        help="Output 3-panel PNG path (default: <workspace>/docs/validation/phase8_imu_validation.png)",
    )
    parser.add_argument(
        "--report-path",
        type=Path,
        default=None,
        help="Output JSON report path (default: <workspace>/docs/validation/phase8_imu_report.json)",
    )
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=45.0,
        help="Max wall-clock seconds to wait for Gazebo & IMU topics (default: 45.0).",
    )
    parser.add_argument(
        "--stage-wall-timeout",
        type=float,
        default=90.0,
        help="Max wall-clock seconds per validation stage (default: 90.0).",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    workspace = args.workspace.resolve()
    plot_path = (
        args.plot_path
        if args.plot_path is not None
        else workspace / "docs" / "validation" / "phase8_imu_validation.png"
    )
    report_path = (
        args.report_path
        if args.report_path is not None
        else workspace / "docs" / "validation" / "phase8_imu_report.json"
    )

    print("=" * 80)
    print("Dingo-X Phase 8 Live Gazebo Fortress IMU Attitude Estimation Validation")
    print(f"Workspace : {workspace}")
    print(f"Plot      : {plot_path}")
    print(f"Report    : {report_path}")
    print("=" * 80)

    overall_ok, checks, diag = run_live_imu_validation(
        workspace=workspace,
        plot_path=plot_path,
        wait_timeout_s=args.wait_timeout,
        stage_wall_timeout_s=args.stage_wall_timeout,
    )

    report: Dict[str, Any] = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "workspace": str(workspace),
        "overall_status": "PASS" if overall_ok else "FAIL",
        "thresholds_deg": {
            "stage_1_static_stand_rmse": STAGE1_MAX_RMSE_DEG,
            "stage_2_se3_tilt_rmse": STAGE2_MAX_RMSE_DEG,
            "stage_3_dynamic_trot_rmse": STAGE3_MAX_RMSE_DEG,
        },
        "checks": [c.to_dict() for c in checks],
        "diagnostics": diag,
    }

    report_path.parent.mkdir(parents=True, exist_ok=True)
    with report_path.open("w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)

    print("\n" + "=" * 80)
    print(f"PHASE 8 IMU VALIDATION OVERALL STATUS: {report['overall_status']}")
    print(f"Report written to: {report_path}")
    print("=" * 80)
    return 0 if overall_ok else 1


if __name__ == "__main__":
    sys.exit(main())
