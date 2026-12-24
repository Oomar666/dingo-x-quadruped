#!/usr/bin/env python3
"""Phase 11 Automated Headless Gazebo Fortress Benchmark Runner & Plotting Suite.

Runs 7 repeatable A/B and terrain locomotion scenarios on Dingo-X via
`ros2 launch quadruped_bringup sim.launch.py ...` with isolated process groups,
environment session tagging, guaranteed SIGTERM -> SIGKILL cleanup in `finally:`,
`use_sim_time:=true`, and a `/joint_states` + settle-time gate before scoring.

Scenarios (12 isolated Gazebo runs total when `--scenarios all`):
  1. `ramp_12deg_ab`        : 12 deg incline (`ramp.sdf`), MODE_STAND, Stab OFF vs. ON
  2. `cross_slope_10deg_ab` : 10 deg roll (`cross_slope.sdf`), MODE_STAND, Stab OFF vs. ON
  3. `flat_push_ab`         : Flat ground (`flat.sdf`), MODE_STAND, Stab OFF vs. ON + lateral push
  4. `obstacles_slats_ab`   : Discrete slats (`obstacles.sdf`), MODE_TROT, Stab+Reflex OFF vs. ON
  5. `uneven_cobbles_ab`    : Uneven cobbles (`uneven.sdf`), MODE_TROT, Stab+Reflex OFF vs. ON
  6. `low_friction_walk`    : mu=0.95->0.25->0.90 (`friction.sdf`), MODE_CRAWL, Stab+Reflex ON
  7. `ramp_traversal_walk`  : 12 deg incline (`ramp.sdf`), uphill MODE_CRAWL, Stab+Reflex ON

Outputs (written to `--output-dir`, default `docs/results`):
  - `benchmark_summary.json`
  - `phase11_benchmark_comparison.png` (4-panel A/B time-series, 175 DPI)
  - `phase11_push_recovery.png`        (2-panel push recovery + BodyPoseCmd/tracking, 175 DPI)
  - `phase11_kpi_summary.png`          (4-panel executive KPI dashboard, 175 DPI)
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
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# -----------------------------------------------------------------------------
# Pure KPI Metrics Import (with graceful local fallback)
# -----------------------------------------------------------------------------
try:
    from quadruped_tests import metrics as _ext_metrics  # type: ignore
except ImportError:
    _ext_metrics = None

# -----------------------------------------------------------------------------
# Analytical Kinematics Import (with graceful local fallback)
# -----------------------------------------------------------------------------
try:
    from quadruped_kinematics.leg_kinematics import (  # type: ignore
        CANONICAL_JOINTS,
        LEG_NAMES,
        BodyPose,
        LegKinematics,
        RobotGeometry,
    )
except ImportError:
    LEG_NAMES = ("fl", "fr", "rl", "rr")
    CANONICAL_JOINTS = (
        "fl_haa_joint", "fl_hfe_joint", "fl_kfe_joint",
        "fr_haa_joint", "fr_hfe_joint", "fr_kfe_joint",
        "rl_haa_joint", "rl_hfe_joint", "rl_kfe_joint",
        "rr_haa_joint", "rr_hfe_joint", "rr_kfe_joint",
    )

    @dataclass(frozen=True)
    class RobotGeometry:  # type: ignore[no-redef]
        l_body_x: float = 0.2233
        w_body_y: float = 0.1220
        l1: float = 0.0520
        l2: float = 0.1300
        l3: float = 0.1381
        r_foot: float = 0.0140
        h_nom: float = 0.2150

    @dataclass(frozen=True)
    class BodyPose:  # type: ignore[no-redef]
        x_offset: float = 0.0
        y_offset: float = 0.0
        z_height: float = 0.2150
        roll: float = 0.0
        pitch: float = 0.0
        yaw: float = 0.0

    class LegKinematics:  # type: ignore[no-redef]
        """Fallback Dingo-X analytical FK and SE(3) body-pose transform."""

        _LEG_SIGNS = ((+1, +1), (+1, -1), (-1, +1), (-1, -1))

        def __init__(self, geometry: Optional[RobotGeometry] = None) -> None:
            self.geometry = geometry if geometry is not None else RobotGeometry()

        def hip_origin(self, leg_idx: int) -> np.ndarray:
            xs, ys = self._LEG_SIGNS[leg_idx]
            return np.array(
                [xs * 0.5 * self.geometry.l_body_x, ys * 0.5 * self.geometry.w_body_y, 0.0],
                dtype=float,
            )

        def forward_kinematics(self, q: Sequence[float], leg_idx: int) -> np.ndarray:
            _, ys = self._LEG_SIGNS[leg_idx]
            q1, q2, q3 = float(q[0]), float(q[1]), float(q[2])
            l1_s = ys * self.geometry.l1
            l2, l3 = self.geometry.l2, self.geometry.l3
            q23 = q2 + q3
            x = -l2 * math.sin(q2) - l3 * math.sin(q23)
            d = l2 * math.cos(q2) + l3 * math.cos(q23)
            c1, s1 = math.cos(q1), math.sin(q1)
            return np.array([x, l1_s * c1 + d * s1, l1_s * s1 - d * c1], dtype=float)

        def foot_in_body_frame(self, q: Sequence[float], leg_idx: int) -> np.ndarray:
            return self.hip_origin(leg_idx) + self.forward_kinematics(q, leg_idx)

        @staticmethod
        def rotation_matrix_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            return np.array(
                [
                    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                    [-sp, cp * sr, cp * cr],
                ],
                dtype=float,
            )

        def body_pose_to_hip_targets(
            self,
            foot_positions_body: np.ndarray,
            body_pose: Optional[BodyPose] = None,
        ) -> np.ndarray:
            pose = body_pose if body_pose is not None else BodyPose(z_height=self.geometry.h_nom)
            dz = pose.z_height - self.geometry.h_nom
            offset = np.array([pose.x_offset, pose.y_offset, dz], dtype=float)
            rot_t = self.rotation_matrix_zyx(pose.roll, pose.pitch, pose.yaw).T
            hip_targets = np.empty((4, 3), dtype=float)
            for i in range(4):
                p_body_corr = rot_t @ (foot_positions_body[i] - offset)
                hip_targets[i] = p_body_corr - self.hip_origin(i)
            return hip_targets


# =============================================================================
# Constants & Verified SDF World Spawn Coordinates
# =============================================================================

DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")
SESSION_ENV_KEY = "DINGO_X_PHASE11_BENCHMARK_SESSION"

MODE_STAND = 0
MODE_CRAWL = 1
MODE_TROT = 2

# Verified spawn coordinates from SDF geometry & Phases 9-10 validation:
#   flat.sdf        : z = 0.0, mu = 0.90 -> z = 0.222 m (+7 mm settle above H_nom=0.215 m)
#   ramp.sdf        : 12 deg incline x in [0.45, 2.015], pitch = -0.20944 rad (-12 deg);
#                     at x = 0.90 m, z_surf = 0.09565 m -> z = 0.322 m parallel to ramp
#   cross_slope.sdf : 10 deg roll x in [0.60, 2.40], roll = +0.17453 rad (+10 deg),
#                     centerline z = 0.0 -> x = 1.20 m, z = 0.226 m parallel to slope
#   obstacles.sdf   : flat spawn pad x in [-0.60, +0.45], slats 14/20/24 mm at x=0.65/1.10/1.55
#   uneven.sdf      : flat spawn pad x in [-0.50, +0.35], cobbles 10-25 mm over x in [0.35, 2.80]
#   friction.sdf    : mu=0.95 (x<0.45) -> mu=0.25 (x in [0.45, 1.45]) -> mu=0.90 (x>1.45);
#                     x = 0.35 m places front feet at 0.462 m (entering mu=0.25) & rear on 0.95
SPAWN_CONFIGS: Dict[str, Dict[str, float]] = {
    "flat": {"x": 0.0, "y": 0.0, "z": 0.222, "roll": 0.0, "pitch": 0.0},
    "ramp": {"x": 0.90, "y": 0.0, "z": 0.322, "roll": 0.0, "pitch": -0.20944},
    "cross_slope": {"x": 1.20, "y": 0.0, "z": 0.226, "roll": 0.17453, "pitch": 0.0},
    "obstacles": {"x": 0.0, "y": 0.0, "z": 0.222, "roll": 0.0, "pitch": 0.0},
    "uneven": {"x": 0.0, "y": 0.0, "z": 0.222, "roll": 0.0, "pitch": 0.0},
    "friction": {"x": 0.35, "y": 0.0, "z": 0.222, "roll": 0.0, "pitch": 0.0},
}

ALL_SCENARIOS: Tuple[str, ...] = (
    "ramp_12deg_ab",
    "cross_slope_10deg_ab",
    "flat_push_ab",
    "obstacles_slats_ab",
    "uneven_cobbles_ab",
    "low_friction_walk",
    "ramp_traversal_walk",
)

PUSH_SETTLE_BAND_DEG = 2.0


# =============================================================================
# KPI Metric Wrappers (delegating to quadruped_tests.metrics when available)
# =============================================================================


def _compute_attitude_metrics(
    t_s: Sequence[float],
    roll_deg: Sequence[float],
    pitch_deg: Sequence[float],
) -> Dict[str, float]:
    t = np.asarray(t_s, dtype=float)
    r = np.asarray(roll_deg, dtype=float)
    p = np.asarray(pitch_deg, dtype=float)
    if r.size == 0 or p.size == 0:
        return {
            "roll_rmse_deg": 0.0,
            "pitch_rmse_deg": 0.0,
            "combined_rmse_deg": 0.0,
            "mean_roll_deg": 0.0,
            "mean_pitch_deg": 0.0,
            "max_abs_roll_deg": 0.0,
            "max_abs_pitch_deg": 0.0,
        }
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_attitude_metrics"):
        res = _ext_metrics.compute_attitude_metrics(t, r, p)
        out = {k: round(float(v), 4) for k, v in res.items() if isinstance(v, (int, float, np.floating))}
        out["combined_rmse_deg"] = round(float(np.sqrt(np.mean(r ** 2 + p ** 2))), 4)
        return out
    r_rmse = float(np.sqrt(np.mean(r ** 2)))
    p_rmse = float(np.sqrt(np.mean(p ** 2)))
    comb_rmse = float(np.sqrt(np.mean(r ** 2 + p ** 2)))
    return {
        "roll_rmse_deg": round(r_rmse, 4),
        "pitch_rmse_deg": round(p_rmse, 4),
        "combined_rmse_deg": round(comb_rmse, 4),
        "mean_roll_deg": round(float(np.mean(r)), 4),
        "mean_pitch_deg": round(float(np.mean(p)), 4),
        "max_abs_roll_deg": round(float(np.max(np.abs(r))), 4),
        "max_abs_pitch_deg": round(float(np.max(np.abs(p))), 4),
    }


def _compute_settling_time(
    t_s: Sequence[float],
    signal_deg: Sequence[float],
    t_impulse_s: float = 0.0,
    band_deg: float = PUSH_SETTLE_BAND_DEG,
    hold_s: float = 0.4,
) -> Dict[str, Any]:
    t = np.asarray(t_s, dtype=float)
    y = np.asarray(signal_deg, dtype=float)
    if t.size == 0 or y.size == 0:
        return {
            "peak_deflection_deg": 0.0,
            "time_to_peak_s": 0.0,
            "settling_time_s": None,
            "settled": False,
            "band_deg": float(band_deg),
        }
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_settling_time"):
        res = _ext_metrics.compute_settling_time(t, y, t_impulse_s=t_impulse_s, band_deg=band_deg, hold_s=hold_s)
        return {
            "peak_deflection_deg": round(float(res["peak_deflection_deg"]), 4),
            "signed_peak_deg": round(float(res["signed_peak_deg"]), 4),
            "time_to_peak_s": round(float(res["time_to_peak_s"]), 4),
            "settling_time_s": round(float(res["settling_time_s"]), 4) if res["settling_time_s"] is not None else None,
            "settled": bool(res["settled"]),
            "band_deg": float(res["band_deg"]),
            "hold_s": float(res["hold_s"]),
        }
    post = t >= t_impulse_s
    t_p, y_p = t[post], y[post]
    abs_p = np.abs(y_p)
    peak_idx = int(np.argmax(abs_p))
    outside = np.where(abs_p >= band_deg)[0]
    if outside.size == 0:
        ts: Optional[float] = 0.0
        settled = True
    elif outside[-1] == (y_p.size - 1):
        ts = None
        settled = False
    else:
        ts = round(float(t_p[outside[-1]] - t_impulse_s), 4)
        settled = True
    return {
        "peak_deflection_deg": round(float(abs_p[peak_idx]), 4),
        "signed_peak_deg": round(float(y_p[peak_idx]), 4),
        "time_to_peak_s": round(float(t_p[peak_idx] - t_impulse_s), 4),
        "settling_time_s": ts,
        "settled": settled,
        "band_deg": float(band_deg),
        "hold_s": float(hold_s),
    }


def _compute_joint_tracking_metrics(
    q_cmd_rad: np.ndarray,
    q_meas_rad: np.ndarray,
) -> Dict[str, Any]:
    if q_cmd_rad.size == 0 or q_meas_rad.size == 0:
        return {"rmse_rad": 0.0, "rmse_deg": 0.0, "max_abs_err_rad": 0.0, "max_abs_err_deg": 0.0}
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_joint_tracking_metrics"):
        res = _ext_metrics.compute_joint_tracking_metrics(q_cmd_rad, q_meas_rad)
        return {
            "rmse_rad": round(float(res["rmse_rad"]), 5),
            "rmse_deg": round(float(res["rmse_deg"]), 4),
            "max_abs_err_rad": round(float(res["max_abs_err_rad"]), 5),
            "max_abs_err_deg": round(float(res["max_abs_err_deg"]), 4),
        }
    err = np.asarray(q_cmd_rad, dtype=float) - np.asarray(q_meas_rad, dtype=float)
    rmse_rad = float(np.sqrt(np.mean(err ** 2)))
    max_rad = float(np.max(np.abs(err)))
    return {
        "rmse_rad": round(rmse_rad, 5),
        "rmse_deg": round(math.degrees(rmse_rad), 4),
        "max_abs_err_rad": round(max_rad, 5),
        "max_abs_err_deg": round(math.degrees(max_rad), 4),
    }


def _compute_foot_placement_metrics(
    foot_cmd_m: np.ndarray,
    foot_meas_m: np.ndarray,
) -> Dict[str, Any]:
    if foot_cmd_m.size == 0 or foot_meas_m.size == 0:
        return {"rmse_3d_mm": 0.0, "mean_3d_err_mm": 0.0, "max_3d_err_mm": 0.0, "z_rmse_mm": 0.0}
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_foot_placement_metrics"):
        res = _ext_metrics.compute_foot_placement_metrics(foot_cmd_m, foot_meas_m)
        return {
            "rmse_3d_mm": round(float(res["rmse_3d_mm"]), 4),
            "mean_3d_err_mm": round(float(res["mean_3d_err_mm"]), 4),
            "max_3d_err_mm": round(float(res["max_3d_err_mm"]), 4),
            "z_rmse_mm": round(float(res["z_rmse_mm"]), 4),
        }
    diff = np.asarray(foot_cmd_m, dtype=float) - np.asarray(foot_meas_m, dtype=float)
    norms_mm = np.linalg.norm(diff, axis=-1) * 1000.0
    z_mm = diff[..., 2] * 1000.0
    return {
        "rmse_3d_mm": round(float(np.sqrt(np.mean(norms_mm ** 2))), 4),
        "mean_3d_err_mm": round(float(np.mean(norms_mm)), 4),
        "max_3d_err_mm": round(float(np.max(norms_mm)), 4),
        "z_rmse_mm": round(float(np.sqrt(np.mean(z_mm ** 2))), 4),
    }


def _compute_locomotion_metrics(
    t_s: Sequence[float],
    x_m: Sequence[float],
    y_m: Sequence[float],
    z_m: Sequence[float],
    vx_cmd_mps: float = 0.0,
) -> Dict[str, float]:
    t = np.asarray(t_s, dtype=float)
    x = np.asarray(x_m, dtype=float)
    y = np.asarray(y_m, dtype=float)
    z = np.asarray(z_m, dtype=float)
    if t.size < 2:
        return {
            "dx_m": 0.0,
            "dy_m": 0.0,
            "duration_s": 0.0,
            "mean_vx_mps": 0.0,
            "speed_ratio": 0.0,
            "min_z_m": 0.0,
            "mean_z_m": 0.0,
        }
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_locomotion_metrics"):
        res = _ext_metrics.compute_locomotion_metrics(t, x, y, z)
        out = {k: round(float(v), 4) for k, v in res.items()}
        out["speed_ratio"] = round((res["mean_vx_mps"] / vx_cmd_mps), 4) if abs(vx_cmd_mps) > 1e-6 else 0.0
        return out
    dur = max(float(t[-1] - t[0]), 1e-6)
    dx = float(x[-1] - x[0])
    dy = float(y[-1] - y[0])
    mean_vx = dx / dur
    ratio = (mean_vx / vx_cmd_mps) if abs(vx_cmd_mps) > 1e-6 else 0.0
    return {
        "dx_m": round(dx, 4),
        "dy_m": round(dy, 4),
        "duration_s": round(dur, 4),
        "mean_vx_mps": round(mean_vx, 4),
        "speed_ratio": round(ratio, 4),
        "min_z_m": round(float(np.min(z)), 4),
        "mean_z_m": round(float(np.mean(z)), 4),
    }


def _compute_reduction_pct(baseline: float, stabilized: float) -> float:
    if _ext_metrics is not None and hasattr(_ext_metrics, "compute_reduction_pct"):
        val = _ext_metrics.compute_reduction_pct(baseline, stabilized)
        if isinstance(val, (int, float, np.floating)) and math.isfinite(float(val)):
            return round(float(val), 2)
    if abs(baseline) < 1e-9:
        return 0.0
    return round(100.0 * (1.0 - float(stabilized) / float(baseline)), 2)


# =============================================================================
# Process & Quaternion Helpers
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


def _count_rising_edges(flags: Sequence[bool]) -> int:
    count = 0
    prev = False
    for f in flags:
        if f and not prev:
            count += 1
        prev = f
    return count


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
    """Guaranteed SIGTERM -> SIGKILL teardown of launched process groups & descendants."""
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
# ROS 2 Full-Telemetry Benchmark Node
# =============================================================================


def build_benchmark_node_class():
    """Lazily import ROS 2 modules so the script can be syntax-checked anywhere."""
    from geometry_msgs.msg import Twist, Vector3Stamped
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import (
        BalanceStatus,
        BodyPoseCmd,
        FootContacts,
        FootTargets,
    )
    from quadruped_interfaces.srv import SetGait, SetStabilization
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    sensor_data_qos = QoSProfile(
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

    class Phase11BenchmarkNode(Node):
        def __init__(self, node_name: str = "phase11_benchmark_runner") -> None:
            super().__init__(
                node_name,
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self._kin = LegKinematics()
            self.latest_clock_sec: Optional[float] = None
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/odom/ground_truth": 0,
                "/quadruped/body_rpy": 0,
                "/joint_states": 0,
                "/position_controller/commands": 0,
                "/quadruped/foot_targets": 0,
                "/quadruped/body_pose_cmd": 0,
                "/quadruped/foot_contacts": 0,
                "/quadruped/balance_status": 0,
            }

            # Latest ZOH command buffers for synchronized joint & foot tracking
            self._latest_q_cmd: Optional[np.ndarray] = None
            self._latest_foot_targets: Optional[np.ndarray] = None
            self._latest_body_pose: BodyPose = BodyPose(z_height=self._kin.geometry.h_nom)
            self._last_track_log_sim: float = -1e9

            # Telemetry histories
            # (t_sim, roll_deg, pitch_deg, yaw_deg, x, y, z)
            self.gt_history: List[Tuple[float, float, float, float, float, float, float]] = []
            # (t_sim, roll_deg, pitch_deg, yaw_deg)
            self.est_rpy_history: List[Tuple[float, float, float, float]] = []
            # (t_sim, q_cmd_12, q_meas_12, qd_meas_12)
            self.joint_track_history: List[Tuple[float, np.ndarray, np.ndarray, np.ndarray]] = []
            # (t_sim, foot_cmd_4x3, foot_meas_4x3)
            self.foot_track_history: List[Tuple[float, np.ndarray, np.ndarray]] = []
            # (t_sim, roll_cmd_deg, pitch_cmd_deg, z_height_m)
            self.body_pose_history: List[Tuple[float, float, float, float]] = []
            # (t_sim, in_contact[4], early_td[4], late_td[4], forces[4])
            self.contact_history: List[
                Tuple[float, Tuple[bool, ...], Tuple[bool, ...], Tuple[bool, ...], Tuple[float, ...]]
            ] = []
            # (t_sim, stab_on, reflex_on, roll_cmd_deg, pitch_cmd_deg, margin_m, stance_cnt)
            self.status_history: List[Tuple[float, bool, bool, float, float, float, int]] = []

            self.create_subscription(Clock, "/clock", self._on_clock, sensor_data_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(Vector3Stamped, "/quadruped/body_rpy", self._on_body_rpy, state_pub_qos)
            self.create_subscription(JointState, "/joint_states", self._on_joint_states, sensor_data_qos)
            self.create_subscription(
                Float64MultiArray, "/position_controller/commands", self._on_joint_cmd, control_cmd_qos
            )
            self.create_subscription(
                FootTargets, "/quadruped/foot_targets", self._on_foot_targets, control_cmd_qos
            )
            self.create_subscription(
                BodyPoseCmd, "/quadruped/body_pose_cmd", self._on_body_pose_cmd, control_cmd_qos
            )
            self.create_subscription(
                FootContacts, "/quadruped/foot_contacts", self._on_foot_contacts, state_pub_qos
            )
            self.create_subscription(
                BalanceStatus, "/quadruped/balance_status", self._on_balance_status, state_pub_qos
            )

            self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", control_cmd_qos)
            self.set_gait_client = self.create_client(SetGait, "/quadruped/set_gait")
            self.set_stab_client = self.create_client(SetStabilization, "/quadruped/set_stabilization")

        def _stamp_or_clock(self, stamp: Any = None) -> float:
            if self.latest_clock_sec is not None:
                return self.latest_clock_sec
            if stamp is not None:
                return float(stamp.sec) + float(stamp.nanosec) * 1e-9
            return 0.0

        def _on_clock(self, msg: Clock) -> None:
            self.latest_clock_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.rx_counts["/clock"] += 1

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            q = msg.pose.pose.orientation
            p = msg.pose.pose.position
            roll, pitch, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
            self.gt_history.append(
                (
                    t_sim,
                    math.degrees(roll),
                    math.degrees(pitch),
                    math.degrees(yaw),
                    float(p.x),
                    float(p.y),
                    float(p.z),
                )
            )

        def _on_body_rpy(self, msg: Vector3Stamped) -> None:
            self.rx_counts["/quadruped/body_rpy"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            self.est_rpy_history.append(
                (
                    t_sim,
                    math.degrees(float(msg.vector.x)),
                    math.degrees(float(msg.vector.y)),
                    math.degrees(float(msg.vector.z)),
                )
            )

        def _on_joint_cmd(self, msg: Float64MultiArray) -> None:
            if len(msg.data) == 12:
                arr = np.asarray(msg.data, dtype=float)
                if np.all(np.isfinite(arr)):
                    self._latest_q_cmd = arr
                    self.rx_counts["/position_controller/commands"] += 1

        def _on_foot_targets(self, msg: FootTargets) -> None:
            if len(msg.foot_positions) == 4:
                pts = np.array(
                    [[float(p.x), float(p.y), float(p.z)] for p in msg.foot_positions],
                    dtype=float,
                )
                if np.all(np.isfinite(pts)):
                    self._latest_foot_targets = pts
                    self.rx_counts["/quadruped/foot_targets"] += 1

        def _on_body_pose_cmd(self, msg: BodyPoseCmd) -> None:
            self.rx_counts["/quadruped/body_pose_cmd"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            z_h = float(msg.z_height) if float(msg.z_height) > 0.05 else self._kin.geometry.h_nom
            self._latest_body_pose = BodyPose(
                x_offset=float(msg.x_offset),
                y_offset=float(msg.y_offset),
                z_height=z_h,
                roll=float(msg.roll),
                pitch=float(msg.pitch),
                yaw=float(msg.yaw),
            )
            self.body_pose_history.append(
                (t_sim, math.degrees(float(msg.roll)), math.degrees(float(msg.pitch)), z_h)
            )

        def _on_joint_states(self, msg: JointState) -> None:
            self.rx_counts["/joint_states"] += 1
            if len(msg.name) < 12 or len(msg.position) < 12:
                return
            pos_map = dict(zip(msg.name, msg.position))
            vel_map = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
            if not all(j in pos_map for j in CANONICAL_JOINTS):
                return

            t_sim = self._stamp_or_clock(msg.header.stamp)
            if (t_sim - self._last_track_log_sim) < 0.018:
                return
            self._last_track_log_sim = t_sim

            q_meas = np.array([float(pos_map[j]) for j in CANONICAL_JOINTS], dtype=float)
            qd_meas = np.array([float(vel_map.get(j, 0.0)) for j in CANONICAL_JOINTS], dtype=float)
            if not np.all(np.isfinite(q_meas)):
                return

            if self._latest_q_cmd is not None:
                self.joint_track_history.append((t_sim, self._latest_q_cmd.copy(), q_meas, qd_meas))

            if self._latest_foot_targets is not None:
                hip_targets = self._kin.body_pose_to_hip_targets(
                    self._latest_foot_targets, body_pose=self._latest_body_pose
                )
                foot_cmd_body = np.empty((4, 3), dtype=float)
                foot_meas_body = np.empty((4, 3), dtype=float)
                for leg_i in range(4):
                    foot_cmd_body[leg_i] = self._kin.hip_origin(leg_i) + hip_targets[leg_i]
                    foot_meas_body[leg_i] = self._kin.foot_in_body_frame(
                        q_meas[3 * leg_i : 3 * leg_i + 3], leg_i
                    )
                self.foot_track_history.append((t_sim, foot_cmd_body, foot_meas_body))

        def _on_foot_contacts(self, msg: FootContacts) -> None:
            self.rx_counts["/quadruped/foot_contacts"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            in_c = tuple(bool(v) for v in msg.in_contact[:4])
            early = tuple(bool(v) for v in msg.early_touchdown[:4])
            late = tuple(bool(v) for v in msg.late_touchdown[:4])
            forces = tuple(float(v) for v in msg.normal_force_n[:4])
            self.contact_history.append((t_sim, in_c, early, late, forces))

        def _on_balance_status(self, msg: BalanceStatus) -> None:
            self.rx_counts["/quadruped/balance_status"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            self.status_history.append(
                (
                    t_sim,
                    bool(msg.stabilization_enabled),
                    bool(msg.contact_reflex_enabled),
                    math.degrees(float(msg.roll_cmd_rad)),
                    math.degrees(float(msg.pitch_cmd_rad)),
                    float(msg.stability_margin_m),
                    int(msg.stance_leg_count),
                )
            )

        def ready(self) -> bool:
            return (
                self.latest_clock_sec is not None
                and self.rx_counts["/joint_states"] >= 10
                and self.rx_counts["/position_controller/commands"] > 0
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/quadruped/body_rpy"] > 0
                and self.rx_counts["/quadruped/foot_targets"] > 0
                and self.rx_counts["/quadruped/foot_contacts"] > 0
                and self.rx_counts["/quadruped/balance_status"] > 0
                and self.set_gait_client.service_is_ready()
                and self.set_stab_client.service_is_ready()
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            for topic in (
                "/joint_states",
                "/position_controller/commands",
                "/odom/ground_truth",
                "/quadruped/body_rpy",
                "/quadruped/foot_targets",
                "/quadruped/foot_contacts",
                "/quadruped/balance_status",
            ):
                if self.rx_counts[topic] <= 0:
                    out.append(topic)
            if not self.set_gait_client.service_is_ready():
                out.append("/quadruped/set_gait")
            if not self.set_stab_client.service_is_ready():
                out.append("/quadruped/set_stabilization")
            return out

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
                return False, "SetGait returned None"
            return bool(resp.success), str(resp.message)

        def call_set_stabilization(
            self,
            executor: Any,
            enable_body_leveling: bool,
            enable_contact_reflex: bool,
            timeout_wall_s: float = 10.0,
        ) -> Tuple[bool, str]:
            req = SetStabilization.Request()
            req.enable_body_leveling = bool(enable_body_leveling)
            req.enable_contact_reflex = bool(enable_contact_reflex)
            fut = self.set_stab_client.call_async(req)
            t0 = time.monotonic()
            while not fut.done():
                if (time.monotonic() - t0) > timeout_wall_s:
                    return False, "Timed out calling /quadruped/set_stabilization"
                executor.spin_once(timeout_sec=0.02)
            resp = fut.result()
            if resp is None:
                return False, "SetStabilization returned None"
            return bool(resp.success), str(resp.message)

    return Phase11BenchmarkNode


# =============================================================================
# Simulation Stepping, Telemetry Extraction & Isolated Launch Runner
# =============================================================================


def _spin_for_sim_duration(
    node: Any,
    executor: Any,
    duration_sim_s: float,
    wall_timeout_s: float,
    on_tick: Optional[Callable[[float], None]] = None,
    tick_period_wall_s: float = 0.04,
) -> Tuple[float, float, float]:
    """Advance simulation by `duration_sim_s`; return `(t_sim0, t_sim1, elapsed_wall_s)`."""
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
                f"Wall timeout ({wall_timeout_s:.1f}s) waiting for {duration_sim_s:.2f}s sim "
                f"(reached {elapsed_sim:.2f}s sim)"
            )

        if on_tick is not None and (now_wall - last_tick) >= tick_period_wall_s:
            on_tick(elapsed_sim)
            last_tick = now_wall

        if elapsed_sim >= duration_sim_s:
            return t_sim0, now_sim, (now_wall - t_wall0)


def _extract_window_telemetry(
    node: Any,
    t0: float,
    t1: float,
    wall_elapsed_s: float,
    vx_cmd_mps: float = 0.0,
    t_origin: Optional[float] = None,
) -> Dict[str, Any]:
    """Slice all telemetry streams over `[t0, t1]` and compute full KPI dictionary."""
    t_ref = t0 if t_origin is None else t_origin

    gt_rows = [r for r in node.gt_history if t0 <= r[0] <= t1]
    if len(gt_rows) < 5:
        raise RuntimeError(f"Insufficient /odom/ground_truth samples ({len(gt_rows)}) in [{t0:.2f}, {t1:.2f}]")

    gt_arr = np.array(gt_rows, dtype=float)
    t_gt = gt_arr[:, 0] - t_ref
    roll_deg = gt_arr[:, 1]
    pitch_deg = gt_arr[:, 2]
    x_m = gt_arr[:, 4]
    y_m = gt_arr[:, 5]
    z_m = gt_arr[:, 6]

    att_kpi = _compute_attitude_metrics(gt_arr[:, 0], roll_deg, pitch_deg)
    loco_kpi = _compute_locomotion_metrics(gt_arr[:, 0], x_m, y_m, z_m, vx_cmd_mps=vx_cmd_mps)

    # IMU estimator vs ground-truth error
    est_rows = [r for r in node.est_rpy_history if t0 <= r[0] <= t1]
    imu_est_kpi: Dict[str, float] = {"sample_count": len(est_rows)}
    if len(est_rows) >= 5:
        est_arr = np.array(est_rows, dtype=float)
        gt_r_interp = np.interp(est_arr[:, 0], gt_arr[:, 0], roll_deg)
        gt_p_interp = np.interp(est_arr[:, 0], gt_arr[:, 0], pitch_deg)
        imu_est_kpi["roll_est_rmse_deg"] = round(float(np.sqrt(np.mean((est_arr[:, 1] - gt_r_interp) ** 2))), 4)
        imu_est_kpi["pitch_est_rmse_deg"] = round(float(np.sqrt(np.mean((est_arr[:, 2] - gt_p_interp) ** 2))), 4)

    # Joint tracking RMSE (12-DOF commanded vs measured)
    jt_rows = [r for r in node.joint_track_history if t0 <= r[0] <= t1]
    if jt_rows:
        t_jt = [round(r[0] - t_ref, 4) for r in jt_rows]
        q_cmd = np.vstack([r[1] for r in jt_rows])
        q_meas = np.vstack([r[2] for r in jt_rows])
        jt_kpi = _compute_joint_tracking_metrics(q_cmd, q_meas)
        jt_err_rms_series_deg = [
            round(math.degrees(float(np.sqrt(np.mean((r[1] - r[2]) ** 2)))), 3) for r in jt_rows
        ]
    else:
        t_jt = []
        jt_kpi = {"rmse_rad": 0.0, "rmse_deg": 0.0, "max_abs_rad": 0.0, "max_abs_deg": 0.0}
        jt_err_rms_series_deg = []

    # Foot placement error (commanded foot target in base_link vs FK of /joint_states)
    ft_rows = [r for r in node.foot_track_history if t0 <= r[0] <= t1]
    if ft_rows:
        f_cmd = np.stack([r[1] for r in ft_rows], axis=0)
        f_meas = np.stack([r[2] for r in ft_rows], axis=0)
        ft_kpi = _compute_foot_placement_metrics(f_cmd, f_meas)
    else:
        ft_kpi = {"rmse_3d_mm": 0.0, "mean_3d_err_mm": 0.0, "max_3d_err_mm": 0.0, "z_rmse_mm": 0.0}

    # Foot contacts & reflex events
    ct_rows = [c for c in node.contact_history if t0 <= c[0] <= t1]
    per_leg_duty: Dict[str, float] = {}
    per_leg_early: Dict[str, int] = {}
    per_leg_late: Dict[str, int] = {}
    if ct_rows:
        for leg_i, leg_name in enumerate(LEG_NAMES):
            c_flags = [c[1][leg_i] for c in ct_rows]
            e_flags = [c[2][leg_i] for c in ct_rows]
            l_flags = [c[3][leg_i] for c in ct_rows]
            per_leg_duty[leg_name] = round(sum(1 for v in c_flags if v) / max(len(c_flags), 1), 3)
            per_leg_early[leg_name] = _count_rising_edges(e_flags)
            per_leg_late[leg_name] = _count_rising_edges(l_flags)
    else:
        for leg_name in LEG_NAMES:
            per_leg_duty[leg_name] = 0.0
            per_leg_early[leg_name] = 0
            per_leg_late[leg_name] = 0

    # Balance status & BodyPoseCmd
    st_rows = [s for s in node.status_history if t0 <= s[0] <= t1]
    margins = [s[5] for s in st_rows if math.isfinite(s[5])]
    min_margin = round(float(min(margins)), 4) if margins else None
    mean_margin = round(float(np.mean(margins)), 4) if margins else None

    bp_rows = [b for b in node.body_pose_history if t0 <= b[0] <= t1]
    t_bp = [round(b[0] - t_ref, 4) for b in bp_rows]
    bp_roll_deg = [round(b[1], 3) for b in bp_rows]
    bp_pitch_deg = [round(b[2], 3) for b in bp_rows]

    # Real-Time Factor
    sim_dur = max(float(t1 - t0), 1e-6)
    rtf = round(sim_dur / max(wall_elapsed_s, 1e-6), 3)

    # Downsample ground truth slightly if > 400 samples to keep JSON crisp
    step = max(1, len(t_gt) // 400)
    return {
        "series": {
            "t_s": [round(float(v), 4) for v in t_gt[::step]],
            "roll_deg": [round(float(v), 3) for v in roll_deg[::step]],
            "pitch_deg": [round(float(v), 3) for v in pitch_deg[::step]],
            "x_m": [round(float(v), 4) for v in x_m[::step]],
            "z_m": [round(float(v), 4) for v in z_m[::step]],
            "t_jt_s": t_jt,
            "joint_err_rms_deg": jt_err_rms_series_deg,
            "t_bp_s": t_bp,
            "body_pose_roll_cmd_deg": bp_roll_deg,
            "body_pose_pitch_cmd_deg": bp_pitch_deg,
        },
        "metrics": {
            "sample_count": int(roll_deg.size),
            "sim_duration_s": round(sim_dur, 3),
            "wall_duration_s": round(wall_elapsed_s, 3),
            "real_time_factor": rtf,
            "attitude": att_kpi,
            "imu_estimator": imu_est_kpi,
            "joint_tracking": jt_kpi,
            "foot_placement": ft_kpi,
            "locomotion": loco_kpi,
            "contacts": {
                "sample_count": len(ct_rows),
                "per_leg_duty": per_leg_duty,
                "early_touchdown_events": sum(per_leg_early.values()),
                "late_touchdown_events": sum(per_leg_late.values()),
                "per_leg_early_events": per_leg_early,
                "per_leg_late_events": per_leg_late,
            },
            "balance": {
                "min_stability_margin_m": min_margin,
                "mean_stability_margin_m": mean_margin,
                "mean_roll_cmd_deg": round(float(np.mean([s[3] for s in st_rows])), 3) if st_rows else 0.0,
                "mean_pitch_cmd_deg": round(float(np.mean([s[4] for s in st_rows])), 3) if st_rows else 0.0,
            },
        },
    }


def _run_isolated_trial(
    label: str,
    world: str,
    enable_body_leveling: bool,
    enable_contact_reflex: bool,
    trial_fn: Callable[[Any, Any, Dict[str, str]], Dict[str, Any]],
    wait_timeout_s: float = 45.0,
    settle_s: float = 4.0,
    stage_wall_timeout_s: float = 90.0,
    spawn_override: Optional[Dict[str, float]] = None,
) -> Dict[str, Any]:
    """Launch Gazebo + full stack in an isolated process group, settle, run `trial_fn`, tear down."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    cfg = spawn_override if spawn_override is not None else SPAWN_CONFIGS[world]
    session_tag = uuid.uuid4().hex[:12]
    sim_cmd = [
        "ros2", "launch", "quadruped_bringup", "sim.launch.py",
        f"world:={world}",
        "headless:=true",
        f"spawn_x:={cfg['x']:.4f}",
        f"spawn_y:={cfg['y']:.4f}",
        f"spawn_z:={cfg['z']:.4f}",
        f"spawn_roll:={cfg['roll']:.5f}",
        f"spawn_pitch:={cfg['pitch']:.5f}",
        "enable_contact_monitor:=true",
    ]
    env = os.environ.copy()
    env[SESSION_ENV_KEY] = session_tag

    sim_proc: Optional[subprocess.Popen] = None
    sim_pgid: Optional[int] = None
    sim_logs: Deque[str] = collections.deque(maxlen=150)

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

    try:
        print(f"[Phase 11] Launching [{label}] world={world} stab={enable_body_leveling} reflex={enable_contact_reflex}")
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

        NodeCls = build_benchmark_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        safe_name = "".join(ch if ch.isalnum() else "_" for ch in label.lower())[:40]
        node = NodeCls(node_name=f"phase11_bench_{safe_name}")
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        t_wait0 = time.monotonic()
        while (time.monotonic() - t_wait0) < wait_timeout_s:
            if sim_proc.poll() is not None:
                raise RuntimeError(f"sim.launch.py exited prematurely (rc={sim_proc.returncode})")
            executor.spin_once(timeout_sec=0.05)
            if node.ready():
                break

        if not node.ready():
            raise RuntimeError(f"Timed out after {wait_timeout_s:.1f}s waiting for: {node.missing()}")

        ok_stab, msg_stab = node.call_set_stabilization(
            executor,
            enable_body_leveling=enable_body_leveling,
            enable_contact_reflex=enable_contact_reflex,
        )
        if not ok_stab:
            raise RuntimeError(f"SetStabilization({enable_body_leveling}, {enable_contact_reflex}) failed: {msg_stab}")

        ok_gait, msg_gait = node.call_set_gait(executor, MODE_STAND)
        if not ok_gait:
            print(f"  [WARN] SetGait(STAND) returned: {msg_gait}")

        # Mandatory settle gate after /joint_states readiness
        _spin_for_sim_duration(node, executor, settle_s, stage_wall_timeout_s)

        result = trial_fn(node, executor, env)
        result["label"] = label
        result["world"] = world
        result["spawn"] = dict(cfg)
        result["stabilization_enabled"] = enable_body_leveling
        result["contact_reflex_enabled"] = enable_contact_reflex
        return result
    except Exception as exc:
        print(f"  [ERROR] Trial [{label}] failed: {exc}")
        return {
            "label": label,
            "world": world,
            "stabilization_enabled": enable_body_leveling,
            "contact_reflex_enabled": enable_contact_reflex,
            "error": str(exc),
            "sim_log_tail": list(sim_logs)[-35:],
        }
    finally:
        try:
            if executor is not None and node is not None:
                executor.remove_node(node)
        except Exception:
            pass
        try:
            if node is not None:
                node.destroy_node()
        except Exception:
            pass
        if rclpy_inited:
            try:
                rclpy.shutdown()
            except Exception:
                pass
        teardown = terminate_process_trees([(sim_proc, sim_pgid)], session_tag)
        if teardown.get("lingering_pids_after_kill"):
            print(f"  [WARN] Lingering PIDs after teardown: {teardown['lingering_pids_after_kill']}")
        time.sleep(0.5)


# =============================================================================
# Trial Closures for the 7 Scenarios
# =============================================================================


def _make_stand_trial(duration_s: float, stage_wall_timeout_s: float):
    def _run(node: Any, executor: Any, _env: Dict[str, str]) -> Dict[str, Any]:
        t0, t1, wall_s = _spin_for_sim_duration(
            node, executor, duration_s, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(0.0),
        )
        return _extract_window_telemetry(node, t0, t1, wall_s, vx_cmd_mps=0.0)

    return _run


def _make_walk_trial(
    gait_mode: int,
    vx_mps: float,
    walk_s: float,
    stage_wall_timeout_s: float,
):
    def _run(node: Any, executor: Any, _env: Dict[str, str]) -> Dict[str, Any]:
        ok_gait, msg_gait = node.call_set_gait(executor, gait_mode)
        if not ok_gait:
            raise RuntimeError(f"SetGait(mode={gait_mode}) failed: {msg_gait}")
        t0, t1, wall_s = _spin_for_sim_duration(
            node, executor, walk_s, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(vx_mps),
        )
        node.publish_cmd_vel(0.0)
        res = _extract_window_telemetry(node, t0, t1, wall_s, vx_cmd_mps=vx_mps)
        res["metrics"]["gait_mode"] = gait_mode
        res["metrics"]["vx_cmd_mps"] = round(vx_mps, 3)
        return res

    return _run


def _make_push_trial(
    push_force_n: float,
    push_torque_nm: float,
    push_duration_s: float,
    push_entity: str,
    push_entity_type: str,
    push_mode: str,
    recovery_s: float,
    stage_wall_timeout_s: float,
):
    def _run(node: Any, executor: Any, env: Dict[str, str]) -> Dict[str, Any]:
        t_win0, _, wall_pre = _spin_for_sim_duration(
            node, executor, 0.5, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(0.0),
        )
        t_push_sim = float(node.latest_clock_sec)

        push_cmd = [
            "ros2", "run", "quadruped_gazebo", "push_disturbance_node.py",
            "--world", "flat",
            "--entity", push_entity,
            "--entity-type", push_entity_type,
            "--mode", push_mode,
            "--fy", f"{push_force_n:.3f}",
            "--tx", f"{push_torque_nm:.3f}",
            "--duration", f"{push_duration_s:.3f}",
        ]
        push_res: Dict[str, Any] = {"rc": -1, "stdout": "", "stderr": ""}

        def _invoke() -> None:
            proc = subprocess.run(
                push_cmd, env=env, capture_output=True, text=True, check=False, timeout=20.0
            )
            push_res["rc"] = proc.returncode
            push_res["stdout"] = proc.stdout.strip()
            push_res["stderr"] = proc.stderr.strip()

        t_thr = threading.Thread(target=_invoke, daemon=True)
        t_thr.start()

        _, t_win1, wall_post = _spin_for_sim_duration(
            node, executor, push_duration_s + recovery_s, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(0.0),
        )
        t_thr.join(timeout=6.0)
        if push_res["rc"] != 0:
            raise RuntimeError(
                f"push_disturbance_node.py failed (rc={push_res['rc']}): {push_res['stderr']}"
            )

        # Detect exact physical impulse onset (strips Ignition CLI ZMQ discovery latency)
        win_gt_raw = [r for r in node.gt_history if t_win0 <= r[0] <= t_win1]
        t_impact_sim = t_push_sim
        for r in win_gt_raw:
            if r[0] >= t_push_sim and abs(r[1]) >= 0.5:
                t_impact_sim = r[0]
                break

        res = _extract_window_telemetry(
            node, t_win0, t_win1, wall_pre + wall_post, vx_cmd_mps=0.0, t_origin=t_impact_sim
        )

        # Compute peak roll deflection & +/-2 deg settling time relative to actual impulse onset
        t_win = [r[0] - t_impact_sim for r in win_gt_raw]
        roll_win = [r[1] for r in win_gt_raw]
        settle_res = _compute_settling_time(t_win, roll_win, t_impulse_s=0.0, band_deg=PUSH_SETTLE_BAND_DEG)

        res["metrics"]["push"] = {
            "push_cmd": " ".join(push_cmd),
            "push_duration_s": round(push_duration_s, 3),
            "cli_transport_latency_s": round(max(0.0, t_impact_sim - t_push_sim), 3),
            "settle_band_deg": PUSH_SETTLE_BAND_DEG,
            "peak_abs_roll_deg": settle_res["peak_deflection_deg"],
            "time_to_peak_s": settle_res["time_to_peak_s"],
            "settling_time_s": settle_res["settling_time_s"],
            "settled": settle_res["settled"],
        }
        return res

    return _run


# =============================================================================
# Publication-Grade Figures (175 DPI, Zero Overlapping Labels)
# =============================================================================


def _style_axis(ax: Any, title: str, xlabel: str, ylabel: str) -> None:
    ax.set_title(title, fontsize=10.2, fontweight="bold", pad=7)
    ax.set_xlabel(xlabel, fontsize=8.8)
    ax.set_ylabel(ylabel, fontsize=8.8, fontweight="bold")
    ax.grid(True, ls=":", alpha=0.55)
    ax.tick_params(labelsize=8.2)


def generate_benchmark_comparison_plot(scenarios: Dict[str, Any], out_path: Path) -> None:
    """Figure 1: 4-panel A/B time-series comparison (175 DPI)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(14.0, 9.2), dpi=175)
    fig.patch.set_facecolor("#FFFFFF")
    ax_ramp, ax_cross, ax_obs, ax_uneven = axes.flat

    # Panel 1: 12 deg Ramp Pitch OFF vs ON
    ramp = scenarios.get("ramp_12deg_ab", {})
    off_r, on_r = ramp.get("off", {}), ramp.get("on", {})
    if "series" in off_r and "series" in on_r:
        ax_ramp.plot(off_r["series"]["t_s"], off_r["series"]["pitch_deg"], color="#D9480F", lw=1.9, ls="--", label="Stab OFF")
        ax_ramp.plot(on_r["series"]["t_s"], on_r["series"]["pitch_deg"], color="#1971C2", lw=2.1, label="Stab ON")
        ax_ramp.axhline(0.0, color="#495057", ls=":", lw=1.0, alpha=0.7)
        r_off = off_r["metrics"]["attitude"]["pitch_rmse_deg"]
        r_on = on_r["metrics"]["attitude"]["pitch_rmse_deg"]
        red = ramp.get("comparison", {}).get("pitch_rmse_reduction_pct", _compute_reduction_pct(r_off, r_on))
        ax_ramp.text(
            0.98, 0.94, f"Pitch RMSE: {r_off:.2f} -> {r_on:.2f} deg\nReduction: {red:.1f}%",
            transform=ax_ramp.transAxes, ha="right", va="top", fontsize=8.2, fontweight="bold",
            color="#1864AB", bbox=dict(boxstyle="round,pad=0.3", fc="#FFFFFF", ec="#74C0FC", alpha=0.94),
        )
        ax_ramp.legend(loc="lower left", fontsize=8.2)
    else:
        ax_ramp.text(0.5, 0.5, "Scenario not run / failed", transform=ax_ramp.transAxes, ha="center", va="center")
    _style_axis(ax_ramp, "1. 12 deg Ramp Pitch Leveling (MODE_STAND)", "Sim Time (s)", "Torso Pitch (deg)")

    # Panel 2: 10 deg Cross-Slope Roll OFF vs ON
    cross = scenarios.get("cross_slope_10deg_ab", {})
    off_c, on_c = cross.get("off", {}), cross.get("on", {})
    if "series" in off_c and "series" in on_c:
        ax_cross.plot(off_c["series"]["t_s"], off_c["series"]["roll_deg"], color="#D9480F", lw=1.9, ls="--", label="Stab OFF")
        ax_cross.plot(on_c["series"]["t_s"], on_c["series"]["roll_deg"], color="#2B8A3E", lw=2.1, label="Stab ON")
        ax_cross.axhline(0.0, color="#495057", ls=":", lw=1.0, alpha=0.7)
        c_off = off_c["metrics"]["attitude"]["roll_rmse_deg"]
        c_on = on_c["metrics"]["attitude"]["roll_rmse_deg"]
        red = cross.get("comparison", {}).get("roll_rmse_reduction_pct", _compute_reduction_pct(c_off, c_on))
        ax_cross.text(
            0.98, 0.94, f"Roll RMSE: {c_off:.2f} -> {c_on:.2f} deg\nReduction: {red:.1f}%",
            transform=ax_cross.transAxes, ha="right", va="top", fontsize=8.2, fontweight="bold",
            color="#2B8A3E", bbox=dict(boxstyle="round,pad=0.3", fc="#FFFFFF", ec="#8CE99A", alpha=0.94),
        )
        ax_cross.legend(loc="lower left", fontsize=8.2)
    else:
        ax_cross.text(0.5, 0.5, "Scenario not run / failed", transform=ax_cross.transAxes, ha="center", va="center")
    _style_axis(ax_cross, "2. 10 deg Cross-Slope Roll Leveling (MODE_STAND)", "Sim Time (s)", "Torso Roll (deg)")

    # Helper for Terrain A/B panels (Attitude norm + Forward X travel)
    def _plot_terrain_ab(
        ax: Any, sc_data: Dict[str, Any], title: str, include_peak_roll: bool = False
    ) -> None:
        off_d, on_d = sc_data.get("off", {}), sc_data.get("on", {})
        if "series" in off_d and "series" in on_d:
            ax_r = ax.twinx()
            att_off = np.hypot(off_d["series"]["roll_deg"], off_d["series"]["pitch_deg"])
            att_on = np.hypot(on_d["series"]["roll_deg"], on_d["series"]["pitch_deg"])
            l1, = ax.plot(off_d["series"]["t_s"], att_off, color="#D9480F", lw=1.6, ls="--", alpha=0.85, label="Tilt |R,P| OFF")
            l2, = ax.plot(on_d["series"]["t_s"], att_on, color="#1971C2", lw=1.9, label="Tilt |R,P| ON")
            l3, = ax_r.plot(off_d["series"]["t_s"], off_d["series"]["x_m"], color="#868E96", lw=1.5, ls=":", label="Travel X OFF")
            l4, = ax_r.plot(on_d["series"]["t_s"], on_d["series"]["x_m"], color="#2B8A3E", lw=1.9, ls="-.", label="Travel X ON")
            ax_r.set_ylabel("Forward X (m)", fontsize=8.8, fontweight="bold", color="#2B8A3E")
            ax_r.tick_params(labelsize=8.0, colors="#2B8A3E")

            peak_tilt = float(max(np.max(att_off), np.max(att_on)))
            ax.set_ylim(0.0, peak_tilt * 1.32 + 1.0)

            x_all = np.concatenate([off_d["series"]["x_m"], on_d["series"]["x_m"]])
            x_min, x_max = float(np.min(x_all)), float(np.max(x_all))
            x_span = max(x_max - x_min, 0.2)
            ax_r.set_ylim(x_min - 0.05 * x_span, x_max + 0.38 * x_span)

            a_off = off_d["metrics"]["attitude"]["combined_rmse_deg"]
            a_on = on_d["metrics"]["attitude"]["combined_rmse_deg"]
            dx_off = off_d["metrics"]["locomotion"]["dx_m"]
            dx_on = on_d["metrics"]["locomotion"]["dx_m"]
            callout_lines = [f"Tilt RMSE: {a_off:.2f} -> {a_on:.2f} deg"]
            if include_peak_roll:
                pr_off = off_d["metrics"]["attitude"]["max_abs_roll_deg"]
                pr_on = on_d["metrics"]["attitude"]["max_abs_roll_deg"]
                pr_red = _compute_reduction_pct(pr_off, pr_on)
                callout_lines.append(f"Peak Roll: {pr_off:.1f} -> {pr_on:.1f} deg (-{pr_red:.1f}%)")
            callout_lines.append(f"dx: {dx_off:.2f} m (OFF) vs {dx_on:.2f} m (ON)")
            ax.text(
                0.98, 0.95,
                "\n".join(callout_lines),
                transform=ax.transAxes, ha="right", va="top", fontsize=7.9, fontweight="bold",
                color="#1864AB", bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#A5D8FF", alpha=0.94),
            )
            lines = [l1, l2, l3, l4]
            ax.legend(lines, [ln.get_label() for ln in lines], loc="upper left", fontsize=7.4, ncol=2)
        else:
            ax.text(0.5, 0.5, "Scenario not run / failed", transform=ax.transAxes, ha="center", va="center")
        _style_axis(ax, title, "Traversal Sim Time (s)", "Combined Tilt |R,P| (deg)")

    _plot_terrain_ab(ax_obs, scenarios.get("obstacles_slats_ab", {}), "3. Discrete Slats (14/20/24 mm, MODE_CRAWL) — OFF vs ON")
    _plot_terrain_ab(ax_uneven, scenarios.get("uneven_cobbles_ab", {}), "4. Uneven Cobbles (10-25 mm, MODE_CRAWL) — OFF vs ON", include_peak_roll=True)

    fig.suptitle("Dingo-X Phase 11 Benchmark: Active Balance & Terrain Adaptation (OFF vs. ON)", fontsize=12.5, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.96])
    fig.savefig(out_path, dpi=175)
    plt.close(fig)


def generate_push_recovery_plot(scenarios: Dict[str, Any], out_path: Path) -> None:
    """Figure 2: 2-panel Flat-Ground Roll Push Disturbance OFF vs ON (175 DPI)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.2, 8.2), dpi=175, sharex=True)
    fig.patch.set_facecolor("#FFFFFF")

    push = scenarios.get("flat_push_ab", {})
    off_p, on_p = push.get("off", {}), push.get("on", {})

    if "series" in off_p and "series" in on_p:
        for ax in (ax1, ax2):
            ax.axvspan(0.0, 0.04, color="#FFE3E3", alpha=0.80, label="Impulse Onset (0.38 N·m·s)" if ax is ax1 else None)
            ax.axvline(0.0, color="#C92A2A", ls=":", lw=1.2)

        # Panel 1: Roll response with +/-2 deg settling band
        ax1.axhspan(-PUSH_SETTLE_BAND_DEG, PUSH_SETTLE_BAND_DEG, color="#D3F9D8", alpha=0.45, label=f"±{PUSH_SETTLE_BAND_DEG:.0f} deg Settling Band")
        ax1.plot(off_p["series"]["t_s"], off_p["series"]["roll_deg"], color="#D9480F", lw=1.9, ls="--", label="Stab OFF Roll")
        ax1.plot(on_p["series"]["t_s"], on_p["series"]["roll_deg"], color="#1971C2", lw=2.2, label="Stab ON Roll")

        m_off = off_p["metrics"]["push"]
        m_on = on_p["metrics"]["push"]
        red_pct = push.get("comparison", {}).get("peak_roll_reduction_pct", 0.0)
        ts_off_str = f"{m_off['settling_time_s']:.2f} s" if m_off["settling_time_s"] is not None else "unsettled"
        ts_on_str = f"{m_on['settling_time_s']:.2f} s" if m_on["settling_time_s"] is not None else "unsettled"
        ax1.text(
            0.985, 0.93,
            f"OFF: Peak = {m_off['peak_abs_roll_deg']:.2f} deg, Settle = {ts_off_str}\n"
            f"ON : Peak = {m_on['peak_abs_roll_deg']:.2f} deg, Settle = {ts_on_str} (Peak -{red_pct:.1f}%)",
            transform=ax1.transAxes, ha="right", va="top", fontsize=8.5, fontweight="bold",
            color="#1864AB", bbox=dict(boxstyle="round,pad=0.32", fc="#FFFFFF", ec="#74C0FC", alpha=0.95),
        )
        ax1.set_xlim(-0.35, 1.55)
        ax1.legend(loc="lower right", fontsize=8.2, ncol=2)

        # Panel 2: Commanded BodyPoseCmd roll correction & 12-DOF Joint Tracking Error
        ax2_r = ax2.twinx()
        lines = []
        if on_p["series"]["t_bp_s"]:
            l1, = ax2.plot(
                on_p["series"]["t_bp_s"], on_p["series"]["body_pose_roll_cmd_deg"],
                color="#0B7285", lw=2.1, label="BodyPoseCmd Roll (ON, deg)"
            )
            lines.append(l1)
        if off_p["series"]["t_jt_s"]:
            l2, = ax2_r.plot(
                off_p["series"]["t_jt_s"], off_p["series"]["joint_err_rms_deg"],
                color="#D9480F", lw=1.6, ls="--", alpha=0.85, label="Joint Track RMS Err OFF (deg)"
            )
            lines.append(l2)
        if on_p["series"]["t_jt_s"]:
            l3, = ax2_r.plot(
                on_p["series"]["t_jt_s"], on_p["series"]["joint_err_rms_deg"],
                color="#5F3DC4", lw=1.8, label="Joint Track RMS Err ON (deg)"
            )
            lines.append(l3)
        ax2_r.set_ylabel("12-DOF Joint Error (deg)", fontsize=8.8, fontweight="bold", color="#5F3DC4")
        ax2_r.tick_params(labelsize=8.2, colors="#5F3DC4")
        if lines:
            ax2.legend(lines, [ln.get_label() for ln in lines], loc="upper right", fontsize=8.0)
    else:
        ax1.text(0.5, 0.5, "flat_push_ab not run / failed", transform=ax1.transAxes, ha="center", va="center")
        ax2.text(0.5, 0.5, "flat_push_ab not run / failed", transform=ax2.transAxes, ha="center", va="center")

    _style_axis(ax1, "1. Lateral Roll Push Disturbance Response (world:=flat, MODE_STAND)", "", "Torso Roll (deg)")
    _style_axis(ax2, "2. Active BodyPoseCmd Correction & 12-DOF Joint Tracking Error", "Time Since Push Onset (s)", "BodyPoseCmd Roll (deg)")

    fig.suptitle("Dingo-X Phase 11 Push Disturbance Recovery (Stabilization OFF vs. ON)", fontsize=12.3, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.96])
    fig.savefig(out_path, dpi=175)
    plt.close(fig)


def generate_kpi_summary_plot(scenarios: Dict[str, Any], out_path: Path) -> None:
    """Figure 3: 4-panel Executive KPI Dashboard (175 DPI)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(14.2, 9.4), dpi=175)
    fig.patch.set_facecolor("#FFFFFF")
    ax_ab, ax_track, ax_loco, ax_rtf = axes.flat

    # Panel 1: Attitude Error Reduction (OFF vs ON grouped bars)
    ab_specs = [
        ("12° Ramp\nPitch", "ramp_12deg_ab", lambda m: m["attitude"]["pitch_rmse_deg"]),
        ("10° Cross\nRoll", "cross_slope_10deg_ab", lambda m: m["attitude"]["roll_rmse_deg"]),
        ("Flat Push\nPeak Roll", "flat_push_ab", lambda m: m["push"]["peak_abs_roll_deg"]),
        ("Obstacles\nTilt RMSE", "obstacles_slats_ab", lambda m: m["attitude"]["combined_rmse_deg"]),
        ("Uneven\nTilt RMSE", "uneven_cobbles_ab", lambda m: m["attitude"]["combined_rmse_deg"]),
    ]
    labels_ab, vals_off, vals_on = [], [], []
    for lbl, key, fn in ab_specs:
        sc = scenarios.get(key, {})
        if "metrics" in sc.get("off", {}) and "metrics" in sc.get("on", {}):
            labels_ab.append(lbl)
            vals_off.append(fn(sc["off"]["metrics"]))
            vals_on.append(fn(sc["on"]["metrics"]))
    if labels_ab:
        x = np.arange(len(labels_ab))
        w = 0.36
        b1 = ax_ab.bar(x - w / 2, vals_off, width=w, color="#E8590C", alpha=0.88, label="Stab OFF")
        b2 = ax_ab.bar(x + w / 2, vals_on, width=w, color="#1971C2", alpha=0.92, label="Stab ON")
        ax_ab.set_xticks(x)
        ax_ab.set_xticklabels(labels_ab, fontsize=8.0)
        for bars in (b1, b2):
            for bar in bars:
                h = bar.get_height()
                ax_ab.text(bar.get_x() + bar.get_width() / 2, h + 0.25, f"{h:.1f}°", ha="center", va="bottom", fontsize=7.5)
        ax_ab.set_ylim(0, max(vals_off + vals_on) * 1.22 + 1.0)
        ax_ab.legend(loc="upper right", fontsize=8.2)
    else:
        ax_ab.text(0.5, 0.5, "No A/B scenarios available", transform=ax_ab.transAxes, ha="center", va="center")
    _style_axis(ax_ab, "1. Attitude Error Reduction (OFF vs. ON)", "", "Attitude Error (deg)")

    # Helper to gather primary ON trials across all 7 scenarios
    primary_trials: List[Tuple[str, Dict[str, Any]]] = []
    short_names = {
        "ramp_12deg_ab": "Ramp\nStand",
        "cross_slope_10deg_ab": "Cross\nStand",
        "flat_push_ab": "Flat\nPush",
        "obstacles_slats_ab": "Slats\nCrawl",
        "uneven_cobbles_ab": "Cobbles\nCrawl",
        "low_friction_walk": "Ice μ=0.25\nCrawl",
        "ramp_traversal_walk": "12° Ramp\nTrot",
    }
    for key in ALL_SCENARIOS:
        sc = scenarios.get(key, {})
        trial = sc.get("on", sc)
        if isinstance(trial, dict) and "metrics" in trial:
            primary_trials.append((short_names[key], trial["metrics"]))

    # Panel 2: 12-DOF Joint Tracking RMSE (deg) & Foot Placement Error (mm)
    if primary_trials:
        x = np.arange(len(primary_trials))
        w = 0.36
        jt_vals = [m["joint_tracking"]["rmse_deg"] for _, m in primary_trials]
        ft_vals = [m["foot_placement"]["rmse_3d_mm"] for _, m in primary_trials]
        ax_tr_r = ax_track.twinx()
        b1 = ax_track.bar(x - w / 2, jt_vals, width=w, color="#5F3DC4", alpha=0.88, label="Joint RMSE (deg)")
        b2 = ax_tr_r.bar(x + w / 2, ft_vals, width=w, color="#0B7285", alpha=0.85, label="Foot Error RMSE (mm)")
        ax_track.set_xticks(x)
        ax_track.set_xticklabels([lbl for lbl, _ in primary_trials], fontsize=7.6)
        ax_track.set_ylim(0, max(jt_vals + [1.0]) * 1.28)
        ax_tr_r.set_ylim(0, max(ft_vals + [2.0]) * 1.28)
        ax_tr_r.set_ylabel("Foot Placement RMSE (mm)", fontsize=8.8, fontweight="bold", color="#0B7285")
        ax_tr_r.tick_params(labelsize=8.0, colors="#0B7285")
        for bar in b1:
            h = bar.get_height()
            ax_track.text(bar.get_x() + bar.get_width() / 2, h, f"{h:.2f}", ha="center", va="bottom", fontsize=7.0, color="#5F3DC4")
        for bar in b2:
            h = bar.get_height()
            ax_tr_r.text(bar.get_x() + bar.get_width() / 2, h, f"{h:.1f}", ha="center", va="bottom", fontsize=7.0, color="#0B7285")
        handles = [b1, b2]
        ax_track.legend(handles, [h.get_label() for h in handles], loc="upper right", fontsize=7.8)
    else:
        ax_track.text(0.5, 0.5, "No tracking metrics available", transform=ax_track.transAxes, ha="center", va="center")
    _style_axis(ax_track, "2. Joint Tracking & Foot Placement Accuracy (Stab ON)", "", "Joint RMSE (deg)")

    # Panel 3: Forward Speed & Travel Distance across Walking Terrains
    walk_keys = [
        ("Slats\n(Crawl 0.08)", "obstacles_slats_ab"),
        ("Cobbles\n(Crawl 0.08)", "uneven_cobbles_ab"),
        ("Ice μ=0.25\n(Crawl 0.08)", "low_friction_walk"),
        ("12° Ramp\n(Trot 0.14)", "ramp_traversal_walk"),
    ]
    w_labels, dx_vals, vx_vals = [], [], []
    for lbl, key in walk_keys:
        sc = scenarios.get(key, {})
        trial = sc.get("on", sc)
        if isinstance(trial, dict) and "metrics" in trial:
            w_labels.append(lbl)
            dx_vals.append(trial["metrics"]["locomotion"]["dx_m"])
            vx_vals.append(trial["metrics"]["locomotion"]["mean_vx_mps"])
    if w_labels:
        x = np.arange(len(w_labels))
        w = 0.36
        ax_l_r = ax_loco.twinx()
        b1 = ax_loco.bar(x - w / 2, dx_vals, width=w, color="#2B8A3E", alpha=0.88, label="Travel dx (m)")
        b2 = ax_l_r.bar(x + w / 2, vx_vals, width=w, color="#1971C2", alpha=0.85, label="Mean Speed vx (m/s)")
        ax_loco.set_xticks(x)
        ax_loco.set_xticklabels(w_labels, fontsize=8.0)
        ax_loco.set_ylim(0, max(dx_vals + [0.3]) * 1.28)
        ax_l_r.set_ylim(0, max(vx_vals + [0.05]) * 1.28)
        ax_l_r.set_ylabel("Mean Speed (m/s)", fontsize=8.8, fontweight="bold", color="#1971C2")
        ax_l_r.tick_params(labelsize=8.0, colors="#1971C2")
        for bar in b1:
            h = bar.get_height()
            ax_loco.text(bar.get_x() + bar.get_width() / 2, h, f"{h:.2f}m", ha="center", va="bottom", fontsize=7.4, color="#2B8A3E")
        for bar in b2:
            h = bar.get_height()
            ax_l_r.text(bar.get_x() + bar.get_width() / 2, h, f"{h:.3f}", ha="center", va="bottom", fontsize=7.4, color="#1971C2")
        ax_loco.legend([b1, b2], [b1.get_label(), b2.get_label()], loc="upper right", fontsize=7.8)
    else:
        ax_loco.text(0.5, 0.5, "No locomotion scenarios available", transform=ax_loco.transAxes, ha="center", va="center")
    _style_axis(ax_loco, "3. Terrain Traversal Progress & Speed (Stab ON)", "", "Forward Travel dx (m)")

    # Panel 4: Real-Time Factor (RTF) & Min Base World Z
    if primary_trials:
        x = np.arange(len(primary_trials))
        rtf_vals = [m["real_time_factor"] for _, m in primary_trials]
        min_z_vals = [m["locomotion"]["min_z_m"] * 100.0 for _, m in primary_trials]  # cm
        ax_r_r = ax_rtf.twinx()
        b1 = ax_rtf.bar(x, rtf_vals, width=0.52, color="#495057", alpha=0.82, label="Sim RTF")
        l2, = ax_r_r.plot(x, min_z_vals, color="#2B8A3E", marker="o", lw=2.0, label="Min Base World Z (cm)")
        ax_rtf.axhline(1.0, color="#ADB5BD", ls="--", lw=1.0)
        ax_rtf.set_xticks(x)
        ax_rtf.set_xticklabels([lbl for lbl, _ in primary_trials], fontsize=7.6)
        ax_rtf.set_ylim(0, max(rtf_vals + [1.1]) * 1.25)
        ax_r_r.set_ylim(0, max(min_z_vals + [25.0]) * 1.25)
        ax_r_r.set_ylabel("Min Base World Z (cm)", fontsize=8.8, fontweight="bold", color="#2B8A3E")
        ax_r_r.tick_params(labelsize=8.0, colors="#2B8A3E")
        for bar in b1:
            h = bar.get_height()
            ax_rtf.text(
                bar.get_x() + bar.get_width() / 2,
                max(h * 0.45, 0.08),
                f"{h:.2f}x",
                ha="center",
                va="center",
                fontsize=7.4,
                fontweight="bold",
                color="#FFFFFF",
            )
        ax_rtf.legend([b1, l2], ["Sim RTF", "Min Base World Z (cm)"], loc="upper right", fontsize=7.8)
    else:
        ax_rtf.text(0.5, 0.5, "No RTF metrics available", transform=ax_rtf.transAxes, ha="center", va="center")
    _style_axis(ax_rtf, "4. Simulation Real-Time Factor (RTF) & Upright Clearance", "", "Real-Time Factor (sim/wall)")

    fig.suptitle("Dingo-X Phase 11 Executive KPI Summary Dashboard", fontsize=12.6, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.96])
    fig.savefig(out_path, dpi=175)
    plt.close(fig)


# =============================================================================
# Scenario Orchestrator & CLI
# =============================================================================


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Phase 11 Automated Headless Gazebo Fortress Benchmark Runner & Plotter."
    )
    parser.add_argument(
        "--scenarios",
        default="all",
        help=(
            "Comma-separated scenario names or 'all'. Choices: "
            + ", ".join(ALL_SCENARIOS)
        ),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("docs/results"),
        help="Output directory for benchmark_summary.json and 3 PNG figures (default: docs/results).",
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=DEFAULT_WORKSPACE,
        help="Path to adaptive_quadruped_ws (used to resolve relative --output-dir).",
    )
    parser.add_argument("--settle-s", type=float, default=4.0, help="Pre-scoring sim settle duration (s).")
    parser.add_argument("--stand-s", type=float, default=4.0, help="Scoring duration for static slope A/B (s).")
    parser.add_argument("--walk-s", type=float, default=7.0, help="Scoring duration for terrain walking trials (s).")
    parser.add_argument("--trot-vx", type=float, default=0.12, help="Forward trot speed for obstacles/uneven (m/s).")
    parser.add_argument("--crawl-vx", type=float, default=0.08, help="Forward crawl speed for friction/ramp (m/s).")
    parser.add_argument("--push-force", type=float, default=0.0, help="Lateral push force fy (N).")
    parser.add_argument("--push-torque", type=float, default=190.0, help="Roll push torque tx (N*m, single-step 0.38 N*m*s @ 500 Hz).")
    parser.add_argument("--push-duration", type=float, default=0.15, help="Push impulse duration for persistent mode (s).")
    parser.add_argument("--push-entity", default="base_link", help="Fallback entity name for push_disturbance_node.py.")
    parser.add_argument("--push-entity-type", default="LINK", choices=["MODEL", "LINK"], help="Ignition Entity.Type.")
    parser.add_argument("--push-mode", default="instantaneous", choices=["persistent", "instantaneous"], help="Wrench mode.")
    parser.add_argument("--push-recovery-s", type=float, default=3.0, help="Post-push recovery observation window (s).")
    parser.add_argument("--wait-timeout", type=float, default=45.0, help="Gazebo + topic readiness timeout (s).")
    parser.add_argument("--stage-timeout", type=float, default=90.0, help="Per-stage wall timeout (s).")
    parser.add_argument(
        "--plot-only",
        type=Path,
        default=None,
        help="Regenerate the 3 PNG figures from an existing benchmark_summary.json without launching Gazebo.",
    )
    return parser.parse_args(argv)


def _resolve_scenarios(raw: str) -> List[str]:
    if raw.strip().lower() == "all":
        return list(ALL_SCENARIOS)
    chosen = [s.strip() for s in raw.split(",") if s.strip()]
    invalid = [s for s in chosen if s not in ALL_SCENARIOS]
    if invalid:
        raise ValueError(f"Unknown scenario(s): {invalid}. Valid: {list(ALL_SCENARIOS)}")
    return chosen


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    ws = args.workspace.resolve()
    out_dir = args.output_dir if args.output_dir.is_absolute() else (ws / args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    summary_path = out_dir / "benchmark_summary.json"
    fig_comp_path = out_dir / "phase11_benchmark_comparison.png"
    fig_push_path = out_dir / "phase11_push_recovery.png"
    fig_kpi_path = out_dir / "phase11_kpi_summary.png"

    if args.plot_only is not None:
        data = json.loads(args.plot_only.read_text(encoding="utf-8"))
        scenarios = data.get("scenarios", {})
        generate_benchmark_comparison_plot(scenarios, fig_comp_path)
        generate_push_recovery_plot(scenarios, fig_push_path)
        generate_kpi_summary_plot(scenarios, fig_kpi_path)
        print(f"[Phase 11] Plots regenerated in {out_dir}")
        return 0

    selected = _resolve_scenarios(args.scenarios)

    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(_signum, _frame):
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _handle_sigterm)

    t_suite_wall0 = time.monotonic()
    scenarios: Dict[str, Any] = {}
    any_error = False

    try:
        for sc_name in selected:
            if sc_name == "ramp_12deg_ab":
                fn = _make_stand_trial(args.stand_s, args.stage_timeout)
                off_r = _run_isolated_trial("ramp_12deg_off", "ramp", False, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                on_r = _run_isolated_trial("ramp_12deg_on", "ramp", True, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                comp: Dict[str, Any] = {}
                if "metrics" in off_r and "metrics" in on_r:
                    comp["pitch_rmse_reduction_pct"] = _compute_reduction_pct(
                        off_r["metrics"]["attitude"]["pitch_rmse_deg"],
                        on_r["metrics"]["attitude"]["pitch_rmse_deg"],
                    )
                else:
                    any_error = True
                scenarios[sc_name] = {"off": off_r, "on": on_r, "comparison": comp}

            elif sc_name == "cross_slope_10deg_ab":
                fn = _make_stand_trial(args.stand_s, args.stage_timeout)
                off_c = _run_isolated_trial("cross_slope_off", "cross_slope", False, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                on_c = _run_isolated_trial("cross_slope_on", "cross_slope", True, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                comp = {}
                if "metrics" in off_c and "metrics" in on_c:
                    comp["roll_rmse_reduction_pct"] = _compute_reduction_pct(
                        off_c["metrics"]["attitude"]["roll_rmse_deg"],
                        on_c["metrics"]["attitude"]["roll_rmse_deg"],
                    )
                else:
                    any_error = True
                scenarios[sc_name] = {"off": off_c, "on": on_c, "comparison": comp}

            elif sc_name == "flat_push_ab":
                fn = _make_push_trial(
                    args.push_force, args.push_torque, args.push_duration,
                    args.push_entity, args.push_entity_type, args.push_mode,
                    args.push_recovery_s, args.stage_timeout,
                )
                off_p = _run_isolated_trial("flat_push_off", "flat", False, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                on_p = _run_isolated_trial("flat_push_on", "flat", True, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                comp = {}
                if "metrics" in off_p and "metrics" in on_p:
                    comp["peak_roll_reduction_pct"] = _compute_reduction_pct(
                        off_p["metrics"]["push"]["peak_abs_roll_deg"],
                        on_p["metrics"]["push"]["peak_abs_roll_deg"],
                    )
                    comp["settling_time_off_s"] = off_p["metrics"]["push"]["settling_time_s"]
                    comp["settling_time_on_s"] = on_p["metrics"]["push"]["settling_time_s"]
                else:
                    any_error = True
                scenarios[sc_name] = {"off": off_p, "on": on_p, "comparison": comp}

            elif sc_name == "obstacles_slats_ab":
                fn = _make_walk_trial(MODE_CRAWL, args.crawl_vx, args.walk_s, args.stage_timeout)
                off_o = _run_isolated_trial("obstacles_off", "obstacles", False, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                on_o = _run_isolated_trial("obstacles_on", "obstacles", True, True, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                comp = {}
                if "metrics" in off_o and "metrics" in on_o:
                    comp["combined_tilt_reduction_pct"] = _compute_reduction_pct(
                        off_o["metrics"]["attitude"]["combined_rmse_deg"],
                        on_o["metrics"]["attitude"]["combined_rmse_deg"],
                    )
                else:
                    any_error = True
                scenarios[sc_name] = {"off": off_o, "on": on_o, "comparison": comp}

            elif sc_name == "uneven_cobbles_ab":
                fn = _make_walk_trial(MODE_CRAWL, args.crawl_vx, args.walk_s, args.stage_timeout)
                off_u = _run_isolated_trial("uneven_off", "uneven", False, False, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                on_u = _run_isolated_trial("uneven_on", "uneven", True, True, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                comp = {}
                if "metrics" in off_u and "metrics" in on_u:
                    comp["combined_tilt_reduction_pct"] = _compute_reduction_pct(
                        off_u["metrics"]["attitude"]["combined_rmse_deg"],
                        on_u["metrics"]["attitude"]["combined_rmse_deg"],
                    )
                else:
                    any_error = True
                scenarios[sc_name] = {"off": off_u, "on": on_u, "comparison": comp}

            elif sc_name == "low_friction_walk":
                fn = _make_walk_trial(MODE_CRAWL, args.crawl_vx, args.walk_s, args.stage_timeout)
                res = _run_isolated_trial("low_friction_on", "friction", True, True, fn, args.wait_timeout, args.settle_s, args.stage_timeout)
                if "error" in res:
                    any_error = True
                scenarios[sc_name] = res

            elif sc_name == "ramp_traversal_walk":
                # Dynamic trot climbing seamlessly from the flat approach (x=0.25 m) onto & up the 12 deg incline
                ramp_approach_spawn = {"x": 0.25, "y": 0.0, "z": 0.222, "roll": 0.0, "pitch": 0.0}
                fn = _make_walk_trial(MODE_TROT, 0.14, args.walk_s, args.stage_timeout)
                res = _run_isolated_trial(
                    "ramp_traversal_on", "ramp", True, False, fn,
                    args.wait_timeout, args.settle_s, args.stage_timeout,
                    spawn_override=ramp_approach_spawn,
                )
                if "error" in res:
                    any_error = True
                scenarios[sc_name] = res

        total_wall_s = round(time.monotonic() - t_suite_wall0, 2)
        summary = {
            "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "phase": 11,
            "suite": "dingo_x_automated_headless_benchmark",
            "total_wall_time_s": total_wall_s,
            "scenarios_executed": selected,
            "spawn_configs": SPAWN_CONFIGS,
            "overall_status": "FAIL" if any_error else "PASS",
            "figures": {
                "comparison": str(fig_comp_path),
                "push_recovery": str(fig_push_path),
                "kpi_summary": str(fig_kpi_path),
            },
            "scenarios": scenarios,
        }
        summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

        generate_benchmark_comparison_plot(scenarios, fig_comp_path)
        generate_push_recovery_plot(scenarios, fig_push_path)
        generate_kpi_summary_plot(scenarios, fig_kpi_path)

        print(f"\n=== Phase 11 Benchmark Complete ({total_wall_s:.1f} s wall) ===")
        print(f"Summary JSON : {summary_path}")
        print(f"Figure 1     : {fig_comp_path}")
        print(f"Figure 2     : {fig_push_path}")
        print(f"Figure 3     : {fig_kpi_path}")
        return 1 if any_error else 0
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == "__main__":
    sys.exit(main())
