#!/usr/bin/env python3
"""Phase 5 Live Gazebo Fortress Physics & SDF Validation Suite for Dingo-X.

Run immediately after `colcon build` with ROS 2 Humble and workspace sourced:
    source /opt/ros/humble/setup.bash
    source /home/mar/ros2_portfolio/adaptive_quadruped_ws/install/setup.bash
    python3 /home/mar/ros2_portfolio/adaptive_quadruped_ws/docs/validation/validate_phase5_gazebo.py

Checks performed:
  Check 1 (All 6 World SDF Schema Validation):
    Runs `ign sdf -k` on all 6 benchmark worlds in `src/quadruped_gazebo/worlds/`:
      - flat.sdf
      - ramp.sdf
      - uneven.sdf
      - obstacles.sdf
      - friction.sdf
      - cross_slope.sdf
    Asserts exit code 0 for every world and extracts basic SDF physics metadata.

  Check 2 (Live Headless Gazebo Fortress Standing & Contact Physics Test):
    Spawns:
      ros2 launch quadruped_bringup gazebo.launch.py world:=flat headless:=true hold_stand:=true
    in its own process group (`start_new_session=True`) with guaranteed
    SIGTERM -> SIGKILL cleanup of ALL descendant processes (`ign`, `gz`, `ruby`,
    `ros2`, `parameter_bridge`) in `finally:`.

    Runs an `rclpy` validator node (`use_sim_time=True`) subscribing to:
      - /clock                              (rosgraph_msgs/msg/Clock)
      - /joint_states                       (sensor_msgs/msg/JointState, SENSOR_DATA QoS)
      - /imu/data_raw                       (sensor_msgs/msg/Imu, SENSOR_DATA QoS)
      - /odom/ground_truth                  (nav_msgs/msg/Odometry, SENSOR_DATA QoS)
      - /quadruped/gz_contacts/{fl,fr,rl,rr}(ros_gz_interfaces/msg/Contacts, SENSOR_DATA QoS)

    Waits up to 35 s wall time for all topics to arrive, records 5.0 s of
    simulated time (settling after the first 1.0 s), and strictly asserts over
    the settled 4.0 s window (t_sim in [t0 + 1.0, t0 + 5.0]):
      1. All 12 canonical joints present in /joint_states and mean(|q - q_nom|) < 0.08 rad
      2. All 4 feet (fl, fr, rl, rr) active ground contact ratio >= 0.85
      3. Ground-truth torso height z_mean in [0.195, 0.230] m and z_std < 0.005 m
      4. Ground-truth torso |roll| < 3.0 deg (0.052 rad) and |pitch| < 3.0 deg (0.052 rad)
      5. IMU accel: mean(a_z) in [9.3, 10.3] m/s^2, |mean(a_x)| < 0.6 m/s^2,
         |mean(a_y)| < 0.6 m/s^2, and IMU publishing rate >= 100 Hz
      6. Measures Real-Time Factor (RTF) and per-topic rates

Outputs:
  - JSON report: docs/validation/phase5_gazebo_report.json
  - 3-panel plot: docs/validation/phase5_standing_check.png
"""

from __future__ import annotations

import argparse
import collections
import datetime
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple

import numpy as np

# Use non-interactive backend before importing pyplot (safe in headless CI/SSH)
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


# =============================================================================
# Locked Architecture Contract Constants (docs/ARCHITECTURE_CONTRACT.md)
# =============================================================================

DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")

WORLD_FILES: Tuple[str, ...] = (
    "flat.sdf",
    "ramp.sdf",
    "uneven.sdf",
    "obstacles.sdf",
    "friction.sdf",
    "cross_slope.sdf",
)

LEGS: Tuple[str, ...] = ("fl", "fr", "rl", "rr")

CANONICAL_12_JOINTS: Tuple[str, ...] = tuple(
    f"{leg}_{j}_joint" for leg in LEGS for j in ("haa", "hfe", "kfe")
)

Q_NOM_MAP: Dict[str, float] = {
    f"{leg}_haa_joint": 0.0 for leg in LEGS
}
Q_NOM_MAP.update({f"{leg}_hfe_joint": 0.7503 for leg in LEGS})
Q_NOM_MAP.update({f"{leg}_kfe_joint": -1.4470 for leg in LEGS})

H_NOM_M = 0.2150

# Acceptance thresholds (locked to Phase 5 verification specification)
MAX_JOINT_MAE_RAD = 0.08
MIN_CONTACT_RATIO = 0.85
CONTACT_FRESHNESS_SIM_S = 0.15  # 200 Hz sensor => 5 ms nominal period; 150 ms catches liftoff cleanly
Z_MEAN_MIN_M = 0.195
Z_MEAN_MAX_M = 0.230
Z_STD_MAX_M = 0.005
MAX_ATTITUDE_RAD = 0.052  # < 3.0 deg (0.052 rad == 2.979 deg, satisfies both strictly)
IMU_AZ_MIN_MPS2 = 9.3
IMU_AZ_MAX_MPS2 = 10.3
IMU_AXY_MAX_MPS2 = 0.6
IMU_MIN_RATE_HZ = 100.0

SESSION_ENV_KEY = "DINGO_X_PHASE5_VAL_SESSION"


# =============================================================================
# Utility & Math Helpers
# =============================================================================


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


def quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to REP-103 intrinsic Z-Y-X (roll, pitch, yaw) in rad."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def find_sdf_check_cmd() -> Optional[List[str]]:
    """Prefer `ign sdf -k` (Gazebo Fortress); fall back to `gz sdf -k` if needed."""
    for exe_name in ("ign", "gz"):
        exe = shutil.which(exe_name)
        if not exe:
            continue
        try:
            probe = subprocess.run(
                [exe, "sdf", "--help"],
                capture_output=True,
                text=True,
                timeout=10,
            )
            if probe.returncode == 0:
                return [exe, "sdf", "-k"]
        except (OSError, subprocess.SubprocessError):
            continue
    return None


def inspect_world_sdf_metadata(sdf_path: Path) -> Dict[str, Any]:
    """Extract basic physics/model metadata from an SDF world file (read-only)."""
    meta: Dict[str, Any] = {}
    try:
        tree = ET.parse(sdf_path)
        root = tree.getroot()
        meta["sdf_version"] = root.attrib.get("version", "unknown")
        world = root.find("world")
        if world is not None:
            meta["world_name"] = world.attrib.get("name", "unknown")
            phys = world.find("physics")
            if phys is not None:
                meta["physics_type"] = phys.attrib.get("type", "unknown")
                mss = phys.find("max_step_size")
                rtf = phys.find("real_time_factor")
                if mss is not None and mss.text:
                    meta["max_step_size_s"] = float(mss.text.strip())
                if rtf is not None and rtf.text:
                    meta["real_time_factor_target"] = float(rtf.text.strip())
            models = world.findall("model")
            meta["model_count"] = len(models)
            meta["model_names"] = [m.attrib.get("name", "") for m in models]
            meta["collision_count"] = len(world.findall(".//collision"))
            meta["plugin_count"] = len(world.findall("plugin"))
    except (ET.ParseError, ValueError, OSError) as exc:
        meta["parse_warning"] = str(exc)
    return meta


def find_pids_with_env_tag(tag_key: str, tag_val: str) -> List[int]:
    """Scan /proc for any lingering descendant processes carrying our session env tag."""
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
            env_bytes = (entry / "environ").read_bytes()
            if needle in env_bytes:
                found.append(pid)
        except OSError:
            continue
    return found


def terminate_launch_tree(
    proc: Optional[subprocess.Popen],
    pgid: Optional[int],
    session_tag: str,
    sigterm_grace_s: float = 5.0,
) -> Dict[str, Any]:
    """Guaranteed cleanup of launched ros2/ign/gz/ruby/parameter_bridge process tree."""
    cleanup_info: Dict[str, Any] = {
        "pgid": pgid,
        "sigterm_sent": False,
        "sigkill_sent": False,
        "lingering_pids_after_kill": [],
    }
    if proc is None and pgid is None:
        return cleanup_info

    # Step 1: SIGTERM entire process group + any session-tagged escaped children
    if pgid is not None:
        try:
            os.killpg(pgid, signal.SIGTERM)
            cleanup_info["sigterm_sent"] = True
        except ProcessLookupError:
            pass
        except PermissionError:
            pass

    for pid in find_pids_with_env_tag(SESSION_ENV_KEY, session_tag):
        try:
            os.kill(pid, signal.SIGTERM)
            cleanup_info["sigterm_sent"] = True
        except OSError:
            pass

    # Step 2: Wait up to sigterm_grace_s for graceful shutdown
    deadline = time.monotonic() + sigterm_grace_s
    while time.monotonic() < deadline:
        proc_done = (proc is None) or (proc.poll() is not None)
        tagged_alive = find_pids_with_env_tag(SESSION_ENV_KEY, session_tag)
        if proc_done and not tagged_alive:
            break
        time.sleep(0.15)

    # Step 3: SIGKILL process group + any remaining tagged descendants
    still_running = (proc is not None and proc.poll() is None) or bool(
        find_pids_with_env_tag(SESSION_ENV_KEY, session_tag)
    )
    if still_running:
        if pgid is not None:
            try:
                os.killpg(pgid, signal.SIGKILL)
                cleanup_info["sigkill_sent"] = True
            except OSError:
                pass
        for pid in find_pids_with_env_tag(SESSION_ENV_KEY, session_tag):
            try:
                os.kill(pid, signal.SIGKILL)
                cleanup_info["sigkill_sent"] = True
            except OSError:
                pass
        time.sleep(0.3)

    # Reap main subprocess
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

    cleanup_info["lingering_pids_after_kill"] = find_pids_with_env_tag(
        SESSION_ENV_KEY, session_tag
    )
    return cleanup_info


# =============================================================================
# Check 1: World SDF Schema Validation
# =============================================================================


def run_check1_world_sdf_validation(workspace: Path) -> Tuple[bool, List[CheckResult]]:
    """Run `ign sdf -k` across all 6 world SDF files and assert exit code 0."""
    worlds_dir = workspace / "src" / "quadruped_gazebo" / "worlds"
    sdf_cmd = find_sdf_check_cmd()
    results: List[CheckResult] = []

    if sdf_cmd is None:
        results.append(
            CheckResult(
                "sdf_cli_available",
                "FAIL",
                "Neither 'ign sdf -k' nor 'gz sdf -k' found on PATH",
            )
        )
        return False, results

    all_passed = True
    for fname in WORLD_FILES:
        world_path = worlds_dir / fname
        check_name = f"sdf_check_{fname.removesuffix('.sdf')}"
        if not world_path.exists():
            all_passed = False
            results.append(
                CheckResult(
                    check_name,
                    "FAIL",
                    f"World SDF file missing: {world_path}",
                    {"path": str(world_path)},
                )
            )
            continue

        cmd = sdf_cmd + [str(world_path)]
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=30,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            all_passed = False
            results.append(
                CheckResult(
                    check_name,
                    "FAIL",
                    f"Failed executing {' '.join(cmd)}: {exc}",
                    {"path": str(world_path)},
                )
            )
            continue

        meta = inspect_world_sdf_metadata(world_path)
        combined_out = (proc.stdout + "\n" + proc.stderr).strip()
        if proc.returncode == 0:
            results.append(
                CheckResult(
                    check_name,
                    "PASS",
                    f"{' '.join(sdf_cmd)} exited 0 ({meta.get('model_count', '?')} models, "
                    f"dt={meta.get('max_step_size_s', '?')} s)",
                    {
                        "path": str(world_path),
                        "cmd": cmd,
                        "returncode": proc.returncode,
                        "metadata": meta,
                        "output": combined_out[:400],
                    },
                )
            )
        else:
            all_passed = False
            results.append(
                CheckResult(
                    check_name,
                    "FAIL",
                    f"{' '.join(sdf_cmd)} exited {proc.returncode}: {combined_out[:400]}",
                    {
                        "path": str(world_path),
                        "cmd": cmd,
                        "returncode": proc.returncode,
                        "metadata": meta,
                        "output": combined_out[:1000],
                    },
                )
            )

    return all_passed, results


# =============================================================================
# Check 2: Live Headless Gazebo Fortress Standing & Contact Physics Validator
# =============================================================================


def build_validator_node_class():
    """Lazily import rclpy and ROS 2 message types so Check 1/CLI help work anywhere."""
    import rclpy  # noqa: F401
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from ros_gz_interfaces.msg import Contacts
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Float64MultiArray

    sensor_data_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
    )
    clock_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )

    class Phase5GazeboValidatorNode(Node):
        """Subscribes to Gazebo Fortress standing telemetry with use_sim_time=True."""

        def __init__(self) -> None:
            super().__init__(
                "phase5_gazebo_validator",
                parameter_overrides=[
                    Parameter("use_sim_time", Parameter.Type.BOOL, True)
                ],
            )
            self.recording: bool = False
            self.latest_clock_sec: Optional[float] = None
            self.t0_sim: Optional[float] = None
            self.wall_t0: Optional[float] = None

            # Topic arrival counters (total since node start)
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/joint_states": 0,
                "/imu/data_raw": 0,
                "/odom/ground_truth": 0,
                "/position_controller/commands": 0,
                **{f"/quadruped/gz_contacts/{leg}": 0 for leg in LEGS},
            }
            self.joint_states_has_all_12: bool = False

            # Last contact event seen before recording starts (for seamless t0 state)
            self.pre_record_last_contact: Dict[str, Optional[Tuple[float, bool, int]]] = {
                leg: None for leg in LEGS
            }

            # Recorded time-series (populated once self.recording == True)
            # Each tuple starts with (sim_time_s, wall_time_s, ...)
            self.clock_samples: List[Tuple[float, float]] = []
            self.joint_samples: List[Tuple[float, float, Dict[str, float]]] = []
            self.imu_samples: List[
                Tuple[float, float, float, float, float, float, float, float]
            ] = []
            self.odom_samples: List[
                Tuple[float, float, float, float, float, float, float, float]
            ] = []
            self.contact_samples: Dict[str, List[Tuple[float, float, bool, int]]] = {
                leg: [] for leg in LEGS
            }

            # Subscriptions
            self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
            self.create_subscription(
                JointState, "/joint_states", self._on_joint_states, sensor_data_qos
            )
            self.create_subscription(
                Imu, "/imu/data_raw", self._on_imu, sensor_data_qos
            )
            self.create_subscription(
                Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos
            )
            self.create_subscription(
                Float64MultiArray,
                "/position_controller/commands",
                self._on_stand_cmd,
                sensor_data_qos,
            )
            for leg in LEGS:
                topic = f"/quadruped/gz_contacts/{leg}"
                self.create_subscription(
                    Contacts,
                    topic,
                    lambda msg, _leg=leg: self._on_contacts(_leg, msg),
                    sensor_data_qos,
                )

        def _resolve_sim_time(self, stamp: Any) -> Optional[float]:
            clk = self.latest_clock_sec
            st = float(stamp.sec) + float(stamp.nanosec) * 1e-9 if stamp is not None else 0.0
            if clk is not None:
                if st > 0.0 and abs(st - clk) <= 2.0:
                    return st
                return clk
            return st if st > 0.0 else None

        def all_required_topics_ready(self) -> bool:
            if self.latest_clock_sec is None:
                return False
            if not self.joint_states_has_all_12:
                return False
            if self.rx_counts["/imu/data_raw"] <= 0:
                return False
            if self.rx_counts["/odom/ground_truth"] <= 0:
                return False
            if self.rx_counts["/position_controller/commands"] <= 0:
                return False
            for leg in LEGS:
                if self.rx_counts[f"/quadruped/gz_contacts/{leg}"] <= 0:
                    return False
            return True

        def missing_topics(self) -> List[str]:
            missing: List[str] = []
            if self.latest_clock_sec is None:
                missing.append("/clock")
            if self.rx_counts["/joint_states"] <= 0:
                missing.append("/joint_states")
            elif not self.joint_states_has_all_12:
                missing.append("/joint_states (incomplete 12 joints)")
            if self.rx_counts["/imu/data_raw"] <= 0:
                missing.append("/imu/data_raw")
            if self.rx_counts["/odom/ground_truth"] <= 0:
                missing.append("/odom/ground_truth")
            if self.rx_counts["/position_controller/commands"] <= 0:
                missing.append("/position_controller/commands")
            for leg in LEGS:
                topic = f"/quadruped/gz_contacts/{leg}"
                if self.rx_counts[topic] <= 0:
                    missing.append(topic)
            return missing

        def start_recording(self) -> None:
            self.t0_sim = self.latest_clock_sec
            self.wall_t0 = time.monotonic()
            self.recording = True
            # Seed initial contact state right at t0 if we received one during startup
            if self.t0_sim is not None and self.wall_t0 is not None:
                for leg in LEGS:
                    prev = self.pre_record_last_contact[leg]
                    if prev is not None:
                        t_prev, active_prev, cnt_prev = prev
                        self.contact_samples[leg].append(
                            (t_prev, self.wall_t0, active_prev, cnt_prev)
                        )

        def _on_clock(self, msg: Clock) -> None:
            t_sim = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.latest_clock_sec = t_sim
            self.rx_counts["/clock"] += 1
            if self.recording:
                self.clock_samples.append((t_sim, time.monotonic()))

        def _on_joint_states(self, msg: JointState) -> None:
            self.rx_counts["/joint_states"] += 1
            pos_map: Dict[str, float] = {}
            for name, pos in zip(msg.name, msg.position):
                pos_map[name] = float(pos)
            if all(j in pos_map for j in CANONICAL_12_JOINTS):
                self.joint_states_has_all_12 = True
            if self.recording:
                t_sim = self._resolve_sim_time(msg.header.stamp)
                if t_sim is not None:
                    self.joint_samples.append((t_sim, time.monotonic(), pos_map))

        def _on_imu(self, msg: Imu) -> None:
            self.rx_counts["/imu/data_raw"] += 1
            if self.recording:
                t_sim = self._resolve_sim_time(msg.header.stamp)
                if t_sim is not None:
                    a = msg.linear_acceleration
                    w = msg.angular_velocity
                    self.imu_samples.append(
                        (
                            t_sim,
                            time.monotonic(),
                            float(a.x),
                            float(a.y),
                            float(a.z),
                            float(w.x),
                            float(w.y),
                            float(w.z),
                        )
                    )

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            if self.recording:
                t_sim = self._resolve_sim_time(msg.header.stamp)
                if t_sim is not None:
                    p = msg.pose.pose.position
                    q = msg.pose.pose.orientation
                    roll, pitch, yaw = quat_to_rpy(
                        float(q.x), float(q.y), float(q.z), float(q.w)
                    )
                    self.odom_samples.append(
                        (
                            t_sim,
                            time.monotonic(),
                            float(p.x),
                            float(p.y),
                            float(p.z),
                            roll,
                            pitch,
                            yaw,
                        )
                    )

        def _on_stand_cmd(self, _msg: Float64MultiArray) -> None:
            self.rx_counts["/position_controller/commands"] += 1

        def _on_contacts(self, leg: str, msg: Contacts) -> None:
            topic = f"/quadruped/gz_contacts/{leg}"
            self.rx_counts[topic] += 1
            t_sim = self._resolve_sim_time(msg.header.stamp)
            n_contacts = len(msg.contacts)
            active = n_contacts > 0
            if t_sim is not None:
                self.pre_record_last_contact[leg] = (t_sim, active, n_contacts)
            if self.recording and t_sim is not None:
                self.contact_samples[leg].append(
                    (t_sim, time.monotonic(), active, n_contacts)
                )

    return Phase5GazeboValidatorNode


def evaluate_contact_grid(
    events: List[Tuple[float, float, bool, int]],
    t_grid: np.ndarray,
    freshness_s: float = CONTACT_FRESHNESS_SIM_S,
) -> np.ndarray:
    """Evaluate binary contact state on a uniform sim-time grid.

    At each sample time `t` in `t_grid`, a foot is considered in active ground
    contact iff the latest received `Contacts` message at `t_msg <= t` reported
    `len(msg.contacts) > 0` AND `(t - t_msg) <= freshness_s`. This accurately
    handles both continuous empty-contact publishers and silent-when-airborne
    Gazebo Fortress contact sensors.
    """
    if not events or len(t_grid) == 0:
        return np.zeros(len(t_grid), dtype=np.float64)

    sorted_events = sorted(events, key=lambda e: e[0])
    times = np.array([e[0] for e in sorted_events], dtype=np.float64)
    actives = np.array([1.0 if e[2] else 0.0 for e in sorted_events], dtype=np.float64)

    idx = np.searchsorted(times, t_grid, side="right") - 1
    out = np.zeros(len(t_grid), dtype=np.float64)
    for k, i in enumerate(idx):
        if i >= 0:
            age = float(t_grid[k] - times[i])
            if actives[i] > 0.5 and age <= freshness_s:
                out[k] = 1.0
    return out


def generate_validation_plot(
    plot_path: Path,
    t0: float,
    settle_s: float,
    sim_duration_s: float,
    odom_samples: List[Tuple[float, float, float, float, float, float, float, float]],
    imu_samples: List[Tuple[float, float, float, float, float, float, float, float]],
    contact_samples: Dict[str, List[Tuple[float, float, bool, int]]],
    joint_metrics: Dict[str, Dict[str, float]],
    overall_pass: bool,
    rtf_total: Optional[float],
    z_mean: Optional[float],
    z_std: Optional[float],
    contact_ratios: Dict[str, float],
) -> None:
    """Generate clean 3-panel Phase 5 standing & contact validation figure."""
    plot_path.parent.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(3, 1, figsize=(12.5, 11.0), dpi=150)
    fig.patch.set_facecolor("white")

    # ------------------------------------------------------------------
    # Panel 1: Torso Height z(t) & Roll / Pitch vs. Relative Sim Time
    # ------------------------------------------------------------------
    ax1 = axes[0]
    ax1_r = ax1.twinx()

    ax1.axvspan(0.0, settle_s, color="#e9ecef", alpha=0.75, zorder=0, label="Settling (0–1 s)")
    ax1.axvline(settle_s, color="#495057", linestyle="--", linewidth=1.1, zorder=1)
    ax1.axhspan(
        Z_MEAN_MIN_M,
        Z_MEAN_MAX_M,
        color="#d0ebff",
        alpha=0.35,
        zorder=0,
        label=f"z band [{Z_MEAN_MIN_M:.3f}, {Z_MEAN_MAX_M:.3f}] m",
    )
    ax1.axhline(
        H_NOM_M,
        color="#1c7ed6",
        linestyle=":",
        linewidth=1.1,
        label=f"H_nom = {H_NOM_M:.3f} m",
    )

    if odom_samples:
        t_od = np.array([s[0] - t0 for s in odom_samples], dtype=np.float64)
        z_od = np.array([s[4] for s in odom_samples], dtype=np.float64)
        roll_deg = np.degrees(np.array([s[5] for s in odom_samples], dtype=np.float64))
        pitch_deg = np.degrees(np.array([s[6] for s in odom_samples], dtype=np.float64))

        l1 = ax1.plot(t_od, z_od, color="#1971c2", linewidth=1.8, label="Torso z (m)")
        l2 = ax1_r.plot(
            t_od, roll_deg, color="#e03131", linewidth=1.3, alpha=0.9, label="Roll (deg)"
        )
        l3 = ax1_r.plot(
            t_od, pitch_deg, color="#2f9e44", linewidth=1.3, alpha=0.9, label="Pitch (deg)"
        )
        max_att_deg = math.degrees(MAX_ATTITUDE_RAD)
        ax1_r.axhline(+max_att_deg, color="#e03131", linestyle="--", linewidth=0.8, alpha=0.5)
        ax1_r.axhline(-max_att_deg, color="#e03131", linestyle="--", linewidth=0.8, alpha=0.5)
        y_att_lim = max(4.0, float(np.max(np.abs(np.concatenate([roll_deg, pitch_deg])))) * 1.25)
        ax1_r.set_ylim(-y_att_lim, y_att_lim)

        z_lo = min(Z_MEAN_MIN_M - 0.015, float(np.min(z_od)) - 0.005)
        z_hi = max(Z_MEAN_MAX_M + 0.015, float(np.max(z_od)) + 0.005)
        ax1.set_ylim(z_lo, z_hi)

        handles_1, labels_1 = ax1.get_legend_handles_labels()
        handles_2, labels_2 = ax1_r.get_legend_handles_labels()
        ax1.legend(
            handles_1 + handles_2,
            labels_1 + labels_2,
            loc="upper right",
            fontsize=8,
            ncol=3,
            framealpha=0.92,
        )
    else:
        ax1.text(0.5, 0.5, "No /odom/ground_truth samples received", ha="center", va="center", transform=ax1.transAxes)

    ax1.set_xlim(0.0, max(sim_duration_s, 1.0))
    ax1.set_ylabel("Torso Height z (m)", color="#1971c2", fontweight="bold")
    ax1_r.set_ylabel("Attitude Roll / Pitch (deg)", color="#495057", fontweight="bold")
    ax1.set_title(
        "Panel 1: Ground-Truth Torso Height z(t) & Attitude (Roll / Pitch) vs. Simulated Time",
        fontsize=10.5,
        fontweight="bold",
        loc="left",
    )
    ax1.grid(True, linestyle=":", alpha=0.5)

    # ------------------------------------------------------------------
    # Panel 2: 4-Foot Ground Contact State & IMU Vertical Acceleration a_z
    # ------------------------------------------------------------------
    ax2 = axes[1]
    ax2_r = ax2.twinx()

    ax2.axvspan(0.0, settle_s, color="#e9ecef", alpha=0.75, zorder=0)
    ax2.axvline(settle_s, color="#495057", linestyle="--", linewidth=1.1, zorder=1)

    t_grid_full = np.linspace(t0, t0 + sim_duration_s, 250)
    t_grid_rel = t_grid_full - t0
    leg_colors = {"fl": "#1971c2", "fr": "#f08c00", "rl": "#2f9e44", "rr": "#9c36b5"}
    y_ticks: List[float] = []
    y_labels: List[str] = []
    for idx, leg in enumerate(LEGS):
        y_base = float(3 - idx)
        state = evaluate_contact_grid(contact_samples[leg], t_grid_full)
        ax2.fill_between(
            t_grid_rel,
            y_base + 0.15,
            y_base + 0.15 + 0.65 * state,
            step="post",
            color=leg_colors[leg],
            alpha=0.65,
            label=f"{leg.upper()} ({contact_ratios.get(leg, 0.0)*100:.1f}%)",
        )
        y_ticks.append(y_base + 0.475)
        y_labels.append(f"{leg.upper()} ({contact_ratios.get(leg, 0.0)*100:.0f}%)")

    ax2.set_yticks(y_ticks)
    ax2.set_yticklabels(y_labels, fontweight="bold")
    ax2.set_ylim(-0.1, 4.1)
    ax2.set_xlim(0.0, max(sim_duration_s, 1.0))
    ax2.set_ylabel("4-Foot Contact State", fontweight="bold")

    ax2_r.axhspan(
        IMU_AZ_MIN_MPS2,
        IMU_AZ_MAX_MPS2,
        color="#fff3bf",
        alpha=0.45,
        zorder=0,
        label=f"IMU a_z band [{IMU_AZ_MIN_MPS2:.1f}, {IMU_AZ_MAX_MPS2:.1f}]",
    )
    ax2_r.axhline(9.81, color="#d9480f", linestyle=":", linewidth=1.1, label="g = 9.81 m/s²")

    if imu_samples:
        t_imu = np.array([s[0] - t0 for s in imu_samples], dtype=np.float64)
        az = np.array([s[4] for s in imu_samples], dtype=np.float64)
        ax2_r.plot(t_imu, az, color="#212529", linewidth=0.9, alpha=0.85, label="IMU a_z (m/s²)")
        az_lo = min(IMU_AZ_MIN_MPS2 - 0.8, float(np.percentile(az, 1)) - 0.5)
        az_hi = max(IMU_AZ_MAX_MPS2 + 0.8, float(np.percentile(az, 99)) + 0.5)
        ax2_r.set_ylim(az_lo, az_hi)

    ax2_r.set_ylabel("IMU a_z (m/s²)", color="#212529", fontweight="bold")
    h2a, l2a = ax2.get_legend_handles_labels()
    h2b, l2b = ax2_r.get_legend_handles_labels()
    ax2.legend(h2a + h2b, l2a + l2b, loc="upper right", fontsize=8, ncol=4, framealpha=0.92)
    ax2.set_title(
        "Panel 2: 4-Foot Ground Contact State (fl/fr/rl/rr) & Raw IMU Vertical Acceleration a_z(t)",
        fontsize=10.5,
        fontweight="bold",
        loc="left",
    )
    ax2.grid(True, axis="x", linestyle=":", alpha=0.5)

    # ------------------------------------------------------------------
    # Panel 3: 12-Joint Tracking Error vs. q_nom (Settled Window)
    # ------------------------------------------------------------------
    ax3 = axes[2]
    x_pos = np.arange(len(CANONICAL_12_JOINTS))
    maes = [joint_metrics.get(j, {}).get("mae_rad", 0.0) for j in CANONICAL_12_JOINTS]
    maxs = [joint_metrics.get(j, {}).get("max_abs_err_rad", 0.0) for j in CANONICAL_12_JOINTS]
    bar_colors = []
    for j in CANONICAL_12_JOINTS:
        if "_haa_" in j:
            bar_colors.append("#1971c2")
        elif "_hfe_" in j:
            bar_colors.append("#f08c00")
        else:
            bar_colors.append("#2f9e44")

    bars = ax3.bar(
        x_pos,
        maes,
        width=0.62,
        color=bar_colors,
        alpha=0.85,
        edgecolor="#212529",
        linewidth=0.7,
        label="Mean |q_meas - q_nom| (settled)",
    )
    ax3.scatter(
        x_pos,
        maxs,
        color="#212529",
        marker="D",
        s=26,
        zorder=5,
        label="Max |q_meas - q_nom| (settled)",
    )
    ax3.axhline(
        MAX_JOINT_MAE_RAD,
        color="#e03131",
        linestyle="--",
        linewidth=1.5,
        label=f"MAE limit = {MAX_JOINT_MAE_RAD:.2f} rad",
    )
    for rect, val in zip(bars, maes):
        ax3.text(
            rect.get_x() + rect.get_width() / 2.0,
            val + 0.002,
            f"{val:.4f}",
            ha="center",
            va="bottom",
            fontsize=7.2,
            rotation=0,
        )

    short_labels = [j.replace("_joint", "") for j in CANONICAL_12_JOINTS]
    ax3.set_xticks(x_pos)
    ax3.set_xticklabels(short_labels, rotation=25, ha="right", fontsize=8.5, fontweight="bold")
    y_max_err = max(MAX_JOINT_MAE_RAD * 1.25, (max(maxs) if maxs else 0.0) * 1.25)
    ax3.set_ylim(0.0, y_max_err)
    ax3.set_ylabel("Tracking Error (rad)", fontweight="bold")
    ax3.set_xlabel("Canonical 12 Joints (blue=HAA, orange=HFE, green=KFE)", fontweight="bold")
    ax3.set_title(
        "Panel 3: 12-Joint Absolute Tracking Error vs. Nominal Stand Pose q_nom = [0.0, +0.7503, -1.4470] rad",
        fontsize=10.5,
        fontweight="bold",
        loc="left",
    )
    ax3.legend(loc="upper right", fontsize=8.5, framealpha=0.92)
    ax3.grid(True, axis="y", linestyle=":", alpha=0.5)

    status_str = "PASS" if overall_pass else "FAIL"
    rtf_str = f"{rtf_total:.2f}x" if rtf_total is not None else "N/A"
    z_str = (
        f"{z_mean:.4f} ± {z_std:.4f} m"
        if (z_mean is not None and z_std is not None)
        else "N/A"
    )
    fig.suptitle(
        f"Dingo-X Phase 5 Gazebo Fortress Standing & Contact Physics Validation  [{status_str}]  |  "
        f"z_settled = {z_str}  |  RTF = {rtf_str}",
        fontsize=12.0,
        fontweight="bold",
        color="#2b8a3e" if overall_pass else "#c92a2a",
        y=0.992,
    )
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.972])
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)


def run_check2_live_gazebo(
    wait_timeout_s: float,
    sim_duration_s: float,
    settle_duration_s: float,
    record_wall_timeout_s: float,
    plot_path: Path,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Launch headless Gazebo Fortress standing test and verify all 6 physics assertions."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    ValidatorNodeCls = build_validator_node_class()

    session_tag = f"phase5_{os.getpid()}_{uuid.uuid4().hex[:8]}"
    child_env = os.environ.copy()
    child_env[SESSION_ENV_KEY] = session_tag

    launch_cmd = [
        "ros2",
        "launch",
        "quadruped_bringup",
        "gazebo.launch.py",
        "world:=flat",
        "headless:=true",
        "hold_stand:=true",
    ]

    log_lines: Deque[str] = collections.deque(maxlen=250)
    proc: Optional[subprocess.Popen] = None
    pgid: Optional[int] = None
    node = None
    executor = None
    rclpy_inited = False

    def _drain_stdout(stream: Any) -> None:
        try:
            for line in iter(stream.readline, ""):
                log_lines.append(line.rstrip("\n"))
        except Exception:
            pass

    results: List[CheckResult] = []
    extra_diag: Dict[str, Any] = {
        "launch_cmd": launch_cmd,
        "session_tag": session_tag,
    }

    # Ensure Ctrl-C / SIGTERM still hits finally: for full Gazebo cleanup
    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt(f"Received signal {signum}")

    signal.signal(signal.SIGTERM, _handle_sigterm)

    try:
        print(f"[Check 2] Launching: {' '.join(launch_cmd)}")
        proc = subprocess.Popen(
            launch_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=child_env,
            start_new_session=True,  # Creates fresh process group (os.setsid)
        )
        pgid = proc.pid
        extra_diag["launch_pid"] = proc.pid
        extra_diag["launch_pgid"] = pgid

        drain_thread = threading.Thread(
            target=_drain_stdout, args=(proc.stdout,), daemon=True
        )
        drain_thread.start()

        rclpy.init(args=None)
        rclpy_inited = True
        node = ValidatorNodeCls()
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        # ------------------------------------------------------------------
        # Stage A: Wait up to wait_timeout_s wall time for all topics
        # ------------------------------------------------------------------
        print(
            f"[Check 2] Waiting up to {wait_timeout_s:.1f} s wall time for "
            "/clock, /joint_states (12 joints), /imu/data_raw, /odom/ground_truth, "
            "/position_controller/commands, and /quadruped/gz_contacts/{fl,fr,rl,rr}..."
        )
        wait_start = time.monotonic()
        launch_exited_early = False
        while time.monotonic() - wait_start < wait_timeout_s:
            executor.spin_once(timeout_sec=0.05)
            if proc.poll() is not None:
                launch_exited_early = True
                break
            if node.all_required_topics_ready():
                break

        wait_elapsed = time.monotonic() - wait_start
        extra_diag["startup_wait_wall_s"] = round(wait_elapsed, 3)
        extra_diag["rx_counts_at_startup"] = dict(node.rx_counts)

        if launch_exited_early:
            results.append(
                CheckResult(
                    "gazebo_launch_and_topic_discovery",
                    "FAIL",
                    f"Launch process exited prematurely (rc={proc.returncode}) after {wait_elapsed:.2f} s; "
                    f"missing topics: {node.missing_topics()}",
                    {"returncode": proc.returncode, "missing_topics": node.missing_topics()},
                )
            )
            extra_diag["launch_log_tail"] = list(log_lines)[-60:]
            return False, results, extra_diag

        if not node.all_required_topics_ready():
            results.append(
                CheckResult(
                    "gazebo_launch_and_topic_discovery",
                    "FAIL",
                    f"Timed out after {wait_timeout_s:.1f} s waiting for topics: {node.missing_topics()}",
                    {"missing_topics": node.missing_topics(), "rx_counts": dict(node.rx_counts)},
                )
            )
            extra_diag["launch_log_tail"] = list(log_lines)[-60:]
            return False, results, extra_diag

        results.append(
            CheckResult(
                "gazebo_launch_and_topic_discovery",
                "PASS",
                f"All 9 required topics (including stand_hold /position_controller/commands) arrived in {wait_elapsed:.2f} s wall time "
                f"(t0_sim={node.latest_clock_sec:.3f} s)",
                {
                    "wait_wall_s": round(wait_elapsed, 3),
                    "t0_sim_s": round(float(node.latest_clock_sec), 4),
                },
            )
        )

        # ------------------------------------------------------------------
        # Stage B: Record sim_duration_s (5.0 s) of simulated time
        # ------------------------------------------------------------------
        node.start_recording()
        t0 = float(node.t0_sim)
        wall_t0 = float(node.wall_t0)
        t_target_end = t0 + sim_duration_s
        t_settle_start = t0 + settle_duration_s
        wall_at_settle_start: Optional[float] = None

        print(
            f"[Check 2] Topics live! Recording {sim_duration_s:.1f} s sim time "
            f"(t_sim in [{t0:.3f}, {t_target_end:.3f}] s; settled window [{t_settle_start:.3f}, {t_target_end:.3f}] s)..."
        )
        while True:
            executor.spin_once(timeout_sec=0.02)
            now_wall = time.monotonic()
            cur_sim = float(node.latest_clock_sec) if node.latest_clock_sec is not None else t0
            if wall_at_settle_start is None and cur_sim >= t_settle_start:
                wall_at_settle_start = now_wall
            if cur_sim >= t_target_end:
                break
            if proc.poll() is not None:
                launch_exited_early = True
                break
            if (now_wall - wall_t0) >= record_wall_timeout_s:
                break

        wall_t_end = time.monotonic()
        t_end = float(node.latest_clock_sec) if node.latest_clock_sec is not None else t0
        recorded_sim_s = t_end - t0
        recorded_wall_s = wall_t_end - wall_t0
        rtf_total = recorded_sim_s / recorded_wall_s if recorded_wall_s > 1e-6 else 0.0
        rtf_settled: Optional[float] = None
        if wall_at_settle_start is not None and (wall_t_end - wall_at_settle_start) > 1e-6:
            rtf_settled = (t_end - t_settle_start) / (wall_t_end - wall_at_settle_start)

        extra_diag["recording"] = {
            "t0_sim_s": round(t0, 4),
            "t_settle_start_s": round(t_settle_start, 4),
            "t_end_sim_s": round(t_end, 4),
            "recorded_sim_s": round(recorded_sim_s, 4),
            "recorded_wall_s": round(recorded_wall_s, 4),
            "rtf_total": round(rtf_total, 4),
            "rtf_settled": round(rtf_settled, 4) if rtf_settled is not None else None,
            "launch_exited_early": launch_exited_early,
        }

        if recorded_sim_s < (sim_duration_s - 0.1):
            results.append(
                CheckResult(
                    "sim_time_recording_window",
                    "FAIL",
                    f"Only recorded {recorded_sim_s:.3f} s of sim time (required {sim_duration_s:.1f} s; "
                    f"wall={recorded_wall_s:.2f} s, launch_exited_early={launch_exited_early})",
                    extra_diag["recording"],
                )
            )
            extra_diag["launch_log_tail"] = list(log_lines)[-60:]

        # Filter samples into settled window [t0 + 1.0, t0 + 5.0]
        t_win_lo = t_settle_start
        t_win_hi = min(t_end, t_target_end)
        settled_dur_s = max(t_win_hi - t_win_lo, 1e-6)

        settled_joints = [s for s in node.joint_samples if t_win_lo <= s[0] <= t_win_hi]
        settled_imu = [s for s in node.imu_samples if t_win_lo <= s[0] <= t_win_hi]
        settled_odom = [s for s in node.odom_samples if t_win_lo <= s[0] <= t_win_hi]
        settled_clock = [s for s in node.clock_samples if t_win_lo <= s[0] <= t_win_hi]

        # ------------------------------------------------------------------
        # Assertion 1: All 12 Canonical Joints Present & MAE < 0.08 rad
        # ------------------------------------------------------------------
        joint_metrics: Dict[str, Dict[str, float]] = {}
        joint_failures: List[str] = []
        if not settled_joints:
            joint_failures.append("No /joint_states samples recorded in settled window")
        else:
            for jname in CANONICAL_12_JOINTS:
                vals = [s[2][jname] for s in settled_joints if jname in s[2]]
                if not vals:
                    joint_failures.append(f"{jname}: missing from settled /joint_states")
                    continue
                arr = np.array(vals, dtype=np.float64)
                errs = np.abs(arr - Q_NOM_MAP[jname])
                mae = float(np.mean(errs))
                max_err = float(np.max(errs))
                joint_metrics[jname] = {
                    "q_nom_rad": Q_NOM_MAP[jname],
                    "q_mean_rad": round(float(np.mean(arr)), 6),
                    "q_std_rad": round(float(np.std(arr)), 6),
                    "mae_rad": round(mae, 6),
                    "max_abs_err_rad": round(max_err, 6),
                    "sample_count": len(vals),
                }
                if mae >= MAX_JOINT_MAE_RAD:
                    joint_failures.append(
                        f"{jname}: MAE={mae:.4f} rad >= {MAX_JOINT_MAE_RAD:.2f} rad"
                    )

        worst_joint_mae = (
            max((m["mae_rad"] for m in joint_metrics.values()), default=float("nan"))
        )
        results.append(
            CheckResult(
                "assert_1_joint_tracking",
                "PASS" if not joint_failures else "FAIL",
                (
                    f"All 12 canonical joints present; worst joint MAE = {worst_joint_mae:.5f} rad "
                    f"(< {MAX_JOINT_MAE_RAD:.2f} rad, {len(settled_joints)} msgs)"
                    if not joint_failures
                    else "; ".join(joint_failures[:6])
                ),
                {
                    "settled_msg_count": len(settled_joints),
                    "worst_joint_mae_rad": round(worst_joint_mae, 6)
                    if math.isfinite(worst_joint_mae)
                    else None,
                    "threshold_mae_rad": MAX_JOINT_MAE_RAD,
                    "per_joint": joint_metrics,
                },
            )
        )

        # ------------------------------------------------------------------
        # Assertion 2: All 4 Feet Active Ground Contacts (ratio >= 0.85)
        # ------------------------------------------------------------------
        t_grid_settled = np.linspace(t_win_lo, t_win_hi, 200)
        contact_ratios: Dict[str, float] = {}
        contact_detail: Dict[str, Any] = {}
        contact_failures: List[str] = []
        for leg in LEGS:
            grid_state = evaluate_contact_grid(
                node.contact_samples[leg], t_grid_settled, CONTACT_FRESHNESS_SIM_S
            )
            ratio = float(np.mean(grid_state))
            contact_ratios[leg] = ratio
            settled_ev = [
                e for e in node.contact_samples[leg] if t_win_lo <= e[0] <= t_win_hi
            ]
            raw_ratio = (
                float(np.mean([1.0 if e[2] else 0.0 for e in settled_ev]))
                if settled_ev
                else 0.0
            )
            contact_detail[leg] = {
                "contact_ratio": round(ratio, 4),
                "raw_settled_msg_count": len(settled_ev),
                "raw_active_msg_ratio": round(raw_ratio, 4),
                "rate_sim_hz": round(len(settled_ev) / settled_dur_s, 2),
            }
            if ratio < MIN_CONTACT_RATIO:
                contact_failures.append(
                    f"{leg}: contact_ratio={ratio:.3f} < {MIN_CONTACT_RATIO:.2f}"
                )

        results.append(
            CheckResult(
                "assert_2_four_foot_contacts",
                "PASS" if not contact_failures else "FAIL",
                (
                    "All 4 feet active in settled window: "
                    + ", ".join(f"{leg}={contact_ratios[leg]*100:.1f}%" for leg in LEGS)
                    if not contact_failures
                    else "; ".join(contact_failures)
                ),
                {
                    "threshold_ratio": MIN_CONTACT_RATIO,
                    "freshness_window_s": CONTACT_FRESHNESS_SIM_S,
                    "per_foot": contact_detail,
                },
            )
        )

        # ------------------------------------------------------------------
        # Assertion 3: Ground-Truth Torso Height z_mean & z_std
        # ------------------------------------------------------------------
        z_mean: Optional[float] = None
        z_std: Optional[float] = None
        if not settled_odom:
            results.append(
                CheckResult(
                    "assert_3_torso_height",
                    "FAIL",
                    "No /odom/ground_truth samples recorded in settled window",
                )
            )
        else:
            xs = np.array([s[2] for s in settled_odom], dtype=np.float64)
            ys = np.array([s[3] for s in settled_odom], dtype=np.float64)
            zs = np.array([s[4] for s in settled_odom], dtype=np.float64)
            z_mean = float(np.mean(zs))
            z_std = float(np.std(zs))
            z_min = float(np.min(zs))
            z_max = float(np.max(zs))
            xy_drift = float(math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]))

            h_errs: List[str] = []
            if not (Z_MEAN_MIN_M <= z_mean <= Z_MEAN_MAX_M):
                h_errs.append(
                    f"z_mean={z_mean:.5f} m outside [{Z_MEAN_MIN_M:.3f}, {Z_MEAN_MAX_M:.3f}] m"
                )
            if z_std >= Z_STD_MAX_M:
                h_errs.append(f"z_std={z_std:.5f} m >= {Z_STD_MAX_M:.4f} m")

            results.append(
                CheckResult(
                    "assert_3_torso_height",
                    "PASS" if not h_errs else "FAIL",
                    (
                        f"z_mean={z_mean:.5f} m (in [{Z_MEAN_MIN_M}, {Z_MEAN_MAX_M}]), "
                        f"z_std={z_std:.5f} m (< {Z_STD_MAX_M}), xy_drift={xy_drift:.4f} m"
                        if not h_errs
                        else "; ".join(h_errs)
                    ),
                    {
                        "z_mean_m": round(z_mean, 6),
                        "z_std_m": round(z_std, 6),
                        "z_min_m": round(z_min, 6),
                        "z_max_m": round(z_max, 6),
                        "xy_drift_m": round(xy_drift, 6),
                        "settled_msg_count": len(settled_odom),
                        "bounds_m": [Z_MEAN_MIN_M, Z_MEAN_MAX_M],
                        "std_limit_m": Z_STD_MAX_M,
                    },
                )
            )

        # ------------------------------------------------------------------
        # Assertion 4: Ground-Truth Torso Attitude |roll|, |pitch| < 3.0 deg
        # ------------------------------------------------------------------
        if not settled_odom:
            results.append(
                CheckResult(
                    "assert_4_torso_attitude",
                    "FAIL",
                    "No /odom/ground_truth samples recorded in settled window",
                )
            )
        else:
            rolls = np.array([s[5] for s in settled_odom], dtype=np.float64)
            pitches = np.array([s[6] for s in settled_odom], dtype=np.float64)
            yaws = np.array([s[7] for s in settled_odom], dtype=np.float64)

            max_abs_roll = float(np.max(np.abs(rolls)))
            max_abs_pitch = float(np.max(np.abs(pitches)))
            mean_roll = float(np.mean(rolls))
            mean_pitch = float(np.mean(pitches))
            std_roll = float(np.std(rolls))
            std_pitch = float(np.std(pitches))

            att_errs: List[str] = []
            if max_abs_roll >= MAX_ATTITUDE_RAD:
                att_errs.append(
                    f"max(|roll|)={max_abs_roll:.4f} rad ({math.degrees(max_abs_roll):.2f} deg) "
                    f">= {MAX_ATTITUDE_RAD:.3f} rad"
                )
            if max_abs_pitch >= MAX_ATTITUDE_RAD:
                att_errs.append(
                    f"max(|pitch|)={max_abs_pitch:.4f} rad ({math.degrees(max_abs_pitch):.2f} deg) "
                    f">= {MAX_ATTITUDE_RAD:.3f} rad"
                )

            results.append(
                CheckResult(
                    "assert_4_torso_attitude",
                    "PASS" if not att_errs else "FAIL",
                    (
                        f"max|roll|={math.degrees(max_abs_roll):.3f} deg ({max_abs_roll:.5f} rad), "
                        f"max|pitch|={math.degrees(max_abs_pitch):.3f} deg ({max_abs_pitch:.5f} rad) "
                        f"[limit < 3.0 deg / {MAX_ATTITUDE_RAD:.3f} rad]"
                        if not att_errs
                        else "; ".join(att_errs)
                    ),
                    {
                        "mean_roll_rad": round(mean_roll, 6),
                        "mean_roll_deg": round(math.degrees(mean_roll), 4),
                        "max_abs_roll_rad": round(max_abs_roll, 6),
                        "max_abs_roll_deg": round(math.degrees(max_abs_roll), 4),
                        "std_roll_rad": round(std_roll, 6),
                        "mean_pitch_rad": round(mean_pitch, 6),
                        "mean_pitch_deg": round(math.degrees(mean_pitch), 4),
                        "max_abs_pitch_rad": round(max_abs_pitch, 6),
                        "max_abs_pitch_deg": round(math.degrees(max_abs_pitch), 4),
                        "std_pitch_rad": round(std_pitch, 6),
                        "yaw_drift_deg": round(math.degrees(float(yaws[-1] - yaws[0])), 4),
                        "limit_rad": MAX_ATTITUDE_RAD,
                    },
                )
            )

        # ------------------------------------------------------------------
        # Assertion 5: IMU Gravity & Publishing Rate (>= 100 Hz)
        # ------------------------------------------------------------------
        if len(settled_imu) < 2:
            results.append(
                CheckResult(
                    "assert_5_imu_gravity_and_rate",
                    "FAIL",
                    f"Insufficient /imu/data_raw samples in settled window ({len(settled_imu)})",
                )
            )
        else:
            ax_arr = np.array([s[2] for s in settled_imu], dtype=np.float64)
            ay_arr = np.array([s[3] for s in settled_imu], dtype=np.float64)
            az_arr = np.array([s[4] for s in settled_imu], dtype=np.float64)
            gx_arr = np.array([s[5] for s in settled_imu], dtype=np.float64)
            gy_arr = np.array([s[6] for s in settled_imu], dtype=np.float64)
            gz_arr = np.array([s[7] for s in settled_imu], dtype=np.float64)

            mean_ax, std_ax = float(np.mean(ax_arr)), float(np.std(ax_arr))
            mean_ay, std_ay = float(np.mean(ay_arr)), float(np.std(ay_arr))
            mean_az, std_az = float(np.mean(az_arr)), float(np.std(az_arr))
            imu_rate_sim_hz = len(settled_imu) / settled_dur_s

            imu_errs: List[str] = []
            if not (IMU_AZ_MIN_MPS2 <= mean_az <= IMU_AZ_MAX_MPS2):
                imu_errs.append(
                    f"mean(a_z)={mean_az:.4f} m/s^2 outside [{IMU_AZ_MIN_MPS2}, {IMU_AZ_MAX_MPS2}]"
                )
            if abs(mean_ax) >= IMU_AXY_MAX_MPS2:
                imu_errs.append(f"|mean(a_x)|={abs(mean_ax):.4f} >= {IMU_AXY_MAX_MPS2}")
            if abs(mean_ay) >= IMU_AXY_MAX_MPS2:
                imu_errs.append(f"|mean(a_y)|={abs(mean_ay):.4f} >= {IMU_AXY_MAX_MPS2}")
            if imu_rate_sim_hz < IMU_MIN_RATE_HZ:
                imu_errs.append(
                    f"IMU rate={imu_rate_sim_hz:.1f} Hz < {IMU_MIN_RATE_HZ:.1f} Hz"
                )

            results.append(
                CheckResult(
                    "assert_5_imu_gravity_and_rate",
                    "PASS" if not imu_errs else "FAIL",
                    (
                        f"mean(a)=[{mean_ax:+.3f}, {mean_ay:+.3f}, {mean_az:+.3f}] m/s^2, "
                        f"rate={imu_rate_sim_hz:.1f} Hz (>= {IMU_MIN_RATE_HZ:.0f} Hz)"
                        if not imu_errs
                        else "; ".join(imu_errs)
                    ),
                    {
                        "mean_accel_mps2": [round(mean_ax, 5), round(mean_ay, 5), round(mean_az, 5)],
                        "std_accel_mps2": [round(std_ax, 5), round(std_ay, 5), round(std_az, 5)],
                        "mean_gyro_rads": [
                            round(float(np.mean(gx_arr)), 6),
                            round(float(np.mean(gy_arr)), 6),
                            round(float(np.mean(gz_arr)), 6),
                        ],
                        "std_gyro_rads": [
                            round(float(np.std(gx_arr)), 6),
                            round(float(np.std(gy_arr)), 6),
                            round(float(np.std(gz_arr)), 6),
                        ],
                        "rate_sim_hz": round(imu_rate_sim_hz, 2),
                        "settled_msg_count": len(settled_imu),
                    },
                )
            )

        # ------------------------------------------------------------------
        # Check 6: RTF & Topic Rate Telemetry Summary
        # ------------------------------------------------------------------
        topic_rates_sim_hz: Dict[str, float] = {
            "/clock": round(len(settled_clock) / settled_dur_s, 2),
            "/joint_states": round(len(settled_joints) / settled_dur_s, 2),
            "/imu/data_raw": round(len(settled_imu) / settled_dur_s, 2),
            "/odom/ground_truth": round(len(settled_odom) / settled_dur_s, 2),
            **{
                f"/quadruped/gz_contacts/{leg}": contact_detail[leg]["rate_sim_hz"]
                for leg in LEGS
            },
        }
        results.append(
            CheckResult(
                "metrics_6_rtf_and_topic_rates",
                "PASS" if rtf_total > 0.0 else "FAIL",
                f"RTF={rtf_total:.3f}x (settled={rtf_settled:.3f}x), "
                f"rates(sim Hz): clock={topic_rates_sim_hz['/clock']}, "
                f"joint_states={topic_rates_sim_hz['/joint_states']}, "
                f"imu={topic_rates_sim_hz['/imu/data_raw']}, "
                f"odom={topic_rates_sim_hz['/odom/ground_truth']}"
                if rtf_settled is not None
                else f"RTF={rtf_total:.3f}x",
                {
                    "rtf_total": round(rtf_total, 4),
                    "rtf_settled": round(rtf_settled, 4) if rtf_settled is not None else None,
                    "recorded_sim_s": round(recorded_sim_s, 4),
                    "recorded_wall_s": round(recorded_wall_s, 4),
                    "topic_rates_sim_hz": topic_rates_sim_hz,
                },
            )
        )

        check2_pass = all(r.status == "PASS" for r in results)

        # Generate 3-panel plot
        try:
            generate_validation_plot(
                plot_path=plot_path,
                t0=t0,
                settle_s=settle_duration_s,
                sim_duration_s=sim_duration_s,
                odom_samples=node.odom_samples,
                imu_samples=node.imu_samples,
                contact_samples=node.contact_samples,
                joint_metrics=joint_metrics,
                overall_pass=check2_pass,
                rtf_total=rtf_total,
                z_mean=z_mean,
                z_std=z_std,
                contact_ratios=contact_ratios,
            )
            extra_diag["plot_path"] = str(plot_path)
            print(f"[Check 2] Saved 3-panel validation plot: {plot_path}")
        except Exception as exc:
            extra_diag["plot_error"] = str(exc)
            print(f"[Check 2] WARNING: failed generating plot: {exc}", file=sys.stderr)

        if not check2_pass:
            extra_diag["launch_log_tail"] = list(log_lines)[-60:]

        return check2_pass, results, extra_diag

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
        cleanup = terminate_launch_tree(proc, pgid, session_tag)
        extra_diag["process_cleanup"] = cleanup
        print(
            f"[Check 2] Cleanup complete (pgid={pgid}, sigterm={cleanup['sigterm_sent']}, "
            f"sigkill={cleanup['sigkill_sent']}, lingering={cleanup['lingering_pids_after_kill']})"
        )


# =============================================================================
# CLI Entrypoint
# =============================================================================


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Phase 5 Gazebo Fortress SDF & Live Standing Physics Validator for Dingo-X"
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=DEFAULT_WORKSPACE,
        help="Path to adaptive_quadruped_ws",
    )
    parser.add_argument(
        "--report-path",
        type=Path,
        default=None,
        help="Output JSON report path (default: <workspace>/docs/validation/phase5_gazebo_report.json)",
    )
    parser.add_argument(
        "--plot-path",
        type=Path,
        default=None,
        help="Output 3-panel PNG path (default: <workspace>/docs/validation/phase5_standing_check.png)",
    )
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=35.0,
        help="Max wall-clock seconds to wait for Gazebo & ROS 2 topics (default: 35.0)",
    )
    parser.add_argument(
        "--sim-duration",
        type=float,
        default=5.0,
        help="Total simulated time to record once topics are live (default: 5.0 s)",
    )
    parser.add_argument(
        "--settle-duration",
        type=float,
        default=1.0,
        help="Initial simulated settling time excluded from assertions (default: 1.0 s)",
    )
    parser.add_argument(
        "--record-wall-timeout",
        type=float,
        default=90.0,
        help="Safety wall-clock cap for recording sim-duration seconds (default: 90.0 s)",
    )
    parser.add_argument(
        "--skip-sdf",
        action="store_true",
        help="Skip Check 1 (SDF schema validation)",
    )
    parser.add_argument(
        "--skip-sim",
        action="store_true",
        help="Skip Check 2 (live headless Gazebo standing physics test)",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    workspace: Path = args.workspace.resolve()
    report_path: Path = (
        args.report_path
        if args.report_path is not None
        else workspace / "docs" / "validation" / "phase5_gazebo_report.json"
    )
    plot_path: Path = (
        args.plot_path
        if args.plot_path is not None
        else workspace / "docs" / "validation" / "phase5_standing_check.png"
    )

    print("=" * 78)
    print("Dingo-X Phase 5 Gazebo Fortress Verification Suite")
    print(f"Workspace : {workspace}")
    print(f"Report    : {report_path}")
    print(f"Plot      : {plot_path}")
    print("=" * 78)

    report: Dict[str, Any] = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "workspace": str(workspace),
        "overall_status": "FAIL",
        "check_1_world_sdf_validation": {"status": "SKIP", "checks": []},
        "check_2_live_gazebo_physics": {"status": "SKIP", "checks": [], "diagnostics": {}},
    }

    check1_ok = True
    if not args.skip_sdf:
        print("\n--- Check 1: All 6 World SDF Schema Validation (`ign sdf -k`) ---")
        check1_ok, c1_results = run_check1_world_sdf_validation(workspace)
        for r in c1_results:
            print(f"  [{r.status:4s}] {r.name:28s} : {r.detail}")
        report["check_1_world_sdf_validation"] = {
            "status": "PASS" if check1_ok else "FAIL",
            "checks": [r.to_dict() for r in c1_results],
        }

    check2_ok = True
    if not args.skip_sim:
        print("\n--- Check 2: Live Headless Gazebo Fortress Standing & Contact Physics ---")
        check2_ok, c2_results, c2_diag = run_check2_live_gazebo(
            wait_timeout_s=args.wait_timeout,
            sim_duration_s=args.sim_duration,
            settle_duration_s=args.settle_duration,
            record_wall_timeout_s=args.record_wall_timeout,
            plot_path=plot_path,
        )
        for r in c2_results:
            print(f"  [{r.status:4s}] {r.name:34s} : {r.detail}")
        report["check_2_live_gazebo_physics"] = {
            "status": "PASS" if check2_ok else "FAIL",
            "checks": [r.to_dict() for r in c2_results],
            "diagnostics": c2_diag,
        }

    overall_ok = check1_ok and check2_ok
    report["overall_status"] = "PASS" if overall_ok else "FAIL"

    report_path.parent.mkdir(parents=True, exist_ok=True)
    with report_path.open("w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)

    print("\n" + "=" * 78)
    print(f"PHASE 5 VALIDATION OVERALL STATUS: {report['overall_status']}")
    print(f"Report written to: {report_path}")
    print("=" * 78)
    return 0 if overall_ok else 1


if __name__ == "__main__":
    sys.exit(main())
