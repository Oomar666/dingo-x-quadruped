#!/usr/bin/env python3
"""Phase 10 Live Gazebo Fortress Terrain-Adaptation & Contact Reflex Validation Suite.

Runs 2 live headless Gazebo Fortress terrain traversal tests with the full
closed-loop control stack (`IK + Gait + IMU + Balance PID + Contact Monitor`)
via `ros2 launch quadruped_bringup sim.launch.py ...` in isolated process
groups with guaranteed SIGTERM -> SIGKILL teardown in `finally:`:

  1. Discrete Slats & Stepped Platform (`world:=obstacles`, spawn x=0.0, z=0.222):
     4.0 s controller settle -> SetStabilization(True, True) -> forward walk
     (`vx = +0.12 m/s` for `7.0 s`) over the 14 mm and 20 mm slats.
     Asserts:
       - forward progress dx > 0.25 m
       - all 4 feet report live /quadruped/foot_contacts activity
       - upright stability: max|roll| < 18 deg, max|pitch| < 18 deg, min_z > 0.14 m
       - logs early-touchdown and late-touchdown reflex event counts.

  2. Uneven Cobble / Slab Field (`world:=uneven`, spawn x=0.0, z=0.222):
     4.0 s controller settle -> SetStabilization(True, True) -> forward walk
     (`vx = +0.12 m/s` for `7.0 s`) across 10-25 mm tilted cobble slabs.
     Asserts:
       - forward progress dx > 0.25 m
       - all 4 feet active on /quadruped/foot_contacts
       - upright stability: max|roll| < 18 deg, max|pitch| < 18 deg, min_z > 0.14 m
       - logs Support Polygon stability margin and reflex event counts.

Outputs:
  - Machine-readable JSON report: docs/validation/phase10_terrain_report.json
  - 3-panel terrain plot:         docs/validation/phase10_terrain_adaptation.png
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

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")
SESSION_ENV_KEY = "DINGO_X_PHASE10_TERRAIN_VAL_SESSION"

LEG_NAMES = ("fl", "fr", "rl", "rr")
MODE_STAND = 0
MODE_CRAWL = 1
MODE_TROT = 2

SPAWN_X = 0.0
SPAWN_Z = 0.222

# Locked Phase 10 acceptance thresholds
MIN_FORWARD_PROGRESS_M = 0.25
MAX_ABS_ROLL_DEG = 18.0
MAX_ABS_PITCH_DEG = 18.0
MIN_TORSO_Z_M = 0.14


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
# ROS 2 Live Terrain Validation Node
# =============================================================================


def build_terrain_validator_node_class():
    """Lazily import ROS 2 modules so the script can be syntax-checked anywhere."""
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import BalanceStatus, FootContacts
    from quadruped_interfaces.srv import SetGait, SetStabilization
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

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

    class Phase10TerrainValidatorNode(Node):
        def __init__(self, node_name: str = "phase10_terrain_validator") -> None:
            super().__init__(
                node_name,
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.latest_clock_sec: Optional[float] = None
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/joint_states": 0,
                "/odom/ground_truth": 0,
                "/quadruped/balance_status": 0,
                "/quadruped/foot_contacts": 0,
            }

            # (t_sim, roll_deg, pitch_deg, x_m, y_m, z_m)
            self.gt_history: List[Tuple[float, float, float, float, float, float]] = []
            # (t_sim, stab_on, reflex_on, margin_m, stance_cnt)
            self.status_history: List[Tuple[float, bool, bool, float, int]] = []
            # (t_sim, in_contact[4], early_td[4], late_td[4], forces[4])
            self.contact_history: List[
                Tuple[float, Tuple[bool, ...], Tuple[bool, ...], Tuple[bool, ...], Tuple[float, ...]]
            ] = []

            self.create_subscription(Clock, "/clock", self._on_clock, sensor_data_qos)
            self.create_subscription(JointState, "/joint_states", self._on_joint_states, sensor_data_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(
                BalanceStatus, "/quadruped/balance_status", self._on_balance_status, state_pub_qos
            )
            self.create_subscription(
                FootContacts, "/quadruped/foot_contacts", self._on_foot_contacts, state_pub_qos
            )

            self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", control_cmd_qos)
            self.set_gait_client = self.create_client(SetGait, "/quadruped/set_gait")
            self.set_stab_client = self.create_client(
                SetStabilization, "/quadruped/set_stabilization"
            )

        def _stamp_or_clock(self, stamp: Any) -> float:
            if self.latest_clock_sec is not None:
                return self.latest_clock_sec
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9

        def _on_clock(self, msg: Clock) -> None:
            self.latest_clock_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.rx_counts["/clock"] += 1

        def _on_joint_states(self, _msg: JointState) -> None:
            self.rx_counts["/joint_states"] += 1

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            q = msg.pose.pose.orientation
            p = msg.pose.pose.position
            roll, pitch, _yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
            self.gt_history.append(
                (t_sim, math.degrees(roll), math.degrees(pitch), float(p.x), float(p.y), float(p.z))
            )

        def _on_balance_status(self, msg: BalanceStatus) -> None:
            self.rx_counts["/quadruped/balance_status"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            self.status_history.append(
                (
                    t_sim,
                    bool(msg.stabilization_enabled),
                    bool(msg.contact_reflex_enabled),
                    float(msg.stability_margin_m),
                    int(msg.stance_leg_count),
                )
            )

        def _on_foot_contacts(self, msg: FootContacts) -> None:
            self.rx_counts["/quadruped/foot_contacts"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            in_c = tuple(bool(v) for v in msg.in_contact[:4])
            early = tuple(bool(v) for v in msg.early_touchdown[:4])
            late = tuple(bool(v) for v in msg.late_touchdown[:4])
            forces = tuple(float(v) for v in msg.normal_force_n[:4])
            self.contact_history.append((t_sim, in_c, early, late, forces))

        def ready(self) -> bool:
            return (
                self.latest_clock_sec is not None
                and self.rx_counts["/joint_states"] >= 10
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/quadruped/balance_status"] > 0
                and self.rx_counts["/quadruped/foot_contacts"] > 0
                and self.set_gait_client.service_is_ready()
                and self.set_stab_client.service_is_ready()
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            for topic in (
                "/joint_states",
                "/odom/ground_truth",
                "/quadruped/balance_status",
                "/quadruped/foot_contacts",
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

    return Phase10TerrainValidatorNode


# =============================================================================
# Simulation Stepping & Isolated Launch Runner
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
                f"Wall timeout ({wall_timeout_s:.1f}s) waiting for {duration_sim_s:.2f}s sim "
                f"(reached {elapsed_sim:.2f}s sim)"
            )

        if on_tick is not None and (now_wall - last_tick) >= tick_period_wall_s:
            on_tick(elapsed_sim)
            last_tick = now_wall

        if elapsed_sim >= duration_sim_s:
            return t_sim0, now_sim


def _count_rising_edges(flags: Sequence[bool]) -> int:
    count = 0
    prev = False
    for f in flags:
        if f and not prev:
            count += 1
        prev = f
    return count


def _run_terrain_trial(
    world: str,
    gait_mode: int,
    vx_mps: float,
    settle_s: float,
    walk_s: float,
    wait_timeout_s: float,
    stage_wall_timeout_s: float,
) -> Dict[str, Any]:
    """Launch Gazebo + full closed-loop stack in an isolated process group and traverse terrain."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    session_tag = uuid.uuid4().hex[:12]
    sim_cmd = [
        "ros2", "launch", "quadruped_bringup", "sim.launch.py",
        f"world:={world}",
        "headless:=true",
        f"spawn_x:={SPAWN_X:.4f}",
        f"spawn_z:={SPAWN_Z:.4f}",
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
        print(f"[Phase 10] Launching {world}: {' '.join(sim_cmd)}")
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

        NodeCls = build_terrain_validator_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        node = NodeCls(node_name=f"phase10_val_{world}")
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        t_wait0 = time.monotonic()
        while (time.monotonic() - t_wait0) < wait_timeout_s:
            if sim_proc.poll() is not None:
                raise RuntimeError(
                    f"sim.launch.py exited prematurely (rc={sim_proc.returncode})"
                )
            executor.spin_once(timeout_sec=0.05)
            if node.ready():
                break

        if not node.ready():
            raise RuntimeError(
                f"Timed out after {wait_timeout_s:.1f}s waiting for: {node.missing()}"
            )

        # Wait settle_s for controllers and initial stance settling
        _spin_for_sim_duration(node, executor, settle_s, stage_wall_timeout_s)

        # Enable full body-leveling PID + proprioceptive contact reflexes
        ok_stab, msg_stab = node.call_set_stabilization(
            executor, enable_body_leveling=True, enable_contact_reflex=True
        )
        if not ok_stab:
            raise RuntimeError(f"SetStabilization(True, True) failed: {msg_stab}")

        # Switch to requested locomotion gait (MODE_TROT or MODE_CRAWL)
        ok_gait, msg_gait = node.call_set_gait(executor, gait_mode)
        if not ok_gait:
            raise RuntimeError(f"SetGait(mode={gait_mode}) failed: {msg_gait}")

        t_walk0, t_walk1 = _spin_for_sim_duration(
            node,
            executor,
            walk_s,
            stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(vx_mps),
        )
        node.publish_cmd_vel(0.0)

        # Slice telemetry strictly over the active traversal window
        gt_rows = [r for r in node.gt_history if t_walk0 <= r[0] <= t_walk1]
        st_rows = [s for s in node.status_history if t_walk0 <= s[0] <= t_walk1]
        ct_rows = [c for c in node.contact_history if t_walk0 <= c[0] <= t_walk1]

        if len(gt_rows) < 10:
            raise RuntimeError("Insufficient /odom/ground_truth samples during traversal")
        if len(ct_rows) < 10:
            raise RuntimeError("Insufficient /quadruped/foot_contacts samples during traversal")

        gt_arr = np.array(gt_rows, dtype=float)
        t_gt = gt_arr[:, 0] - t_walk0
        roll_deg = gt_arr[:, 1]
        pitch_deg = gt_arr[:, 2]
        x_m = gt_arr[:, 3]
        z_m = gt_arr[:, 5]

        dx_m = float(x_m[-1] - x_m[0])
        max_abs_roll = float(np.max(np.abs(roll_deg)))
        max_abs_pitch = float(np.max(np.abs(pitch_deg)))
        roll_rmse = float(np.sqrt(np.mean(roll_deg ** 2)))
        pitch_rmse = float(np.sqrt(np.mean(pitch_deg ** 2)))
        min_z = float(np.min(z_m))
        mean_z = float(np.mean(z_m))

        t_st = [s[0] - t_walk0 for s in st_rows]
        margins = [s[3] for s in st_rows if math.isfinite(s[3])]
        min_margin = float(min(margins)) if margins else float("nan")
        mean_margin = float(np.mean(margins)) if margins else float("nan")

        # Per-leg contact activity and reflex event statistics
        t_ct = [c[0] - t_walk0 for c in ct_rows]
        per_leg_contact_samples: Dict[str, int] = {}
        per_leg_contact_duty: Dict[str, float] = {}
        per_leg_early_events: Dict[str, int] = {}
        per_leg_late_events: Dict[str, int] = {}
        early_event_pts: List[Tuple[float, int]] = []
        late_event_pts: List[Tuple[float, int]] = []
        in_contact_matrix: List[List[bool]] = []

        for leg_i, leg_name in enumerate(LEG_NAMES):
            c_flags = [c[1][leg_i] for c in ct_rows]
            e_flags = [c[2][leg_i] for c in ct_rows]
            l_flags = [c[3][leg_i] for c in ct_rows]
            in_contact_matrix.append(c_flags)
            c_cnt = sum(1 for v in c_flags if v)
            per_leg_contact_samples[leg_name] = c_cnt
            per_leg_contact_duty[leg_name] = round(c_cnt / max(len(c_flags), 1), 3)
            per_leg_early_events[leg_name] = _count_rising_edges(e_flags)
            per_leg_late_events[leg_name] = _count_rising_edges(l_flags)

            prev_e = False
            prev_l = False
            for idx_t, t_val in enumerate(t_ct):
                if e_flags[idx_t] and not prev_e:
                    early_event_pts.append((t_val, leg_i))
                if l_flags[idx_t] and not prev_l:
                    late_event_pts.append((t_val, leg_i))
                prev_e = e_flags[idx_t]
                prev_l = l_flags[idx_t]

        all_4_feet_active = all(per_leg_contact_samples[leg] > 0 for leg in LEG_NAMES)
        total_early = sum(per_leg_early_events.values())
        total_late = sum(per_leg_late_events.values())

        return {
            "world": world,
            "t_gt": t_gt.tolist(),
            "roll_deg": roll_deg.tolist(),
            "pitch_deg": pitch_deg.tolist(),
            "x_m": x_m.tolist(),
            "z_m": z_m.tolist(),
            "t_st": t_st,
            "margin_m": [s[3] for s in st_rows],
            "t_ct": t_ct,
            "in_contact_matrix": in_contact_matrix,
            "early_event_pts": early_event_pts,
            "late_event_pts": late_event_pts,
            "metrics": {
                "gait_mode": gait_mode,
                "vx_cmd_mps": round(vx_mps, 3),
                "walk_duration_s": round(float(t_walk1 - t_walk0), 3),
                "dx_travel_m": round(dx_m, 4),
                "max_abs_roll_deg": round(max_abs_roll, 3),
                "max_abs_pitch_deg": round(max_abs_pitch, 3),
                "roll_rmse_deg": round(roll_rmse, 3),
                "pitch_rmse_deg": round(pitch_rmse, 3),
                "min_z_m": round(min_z, 4),
                "mean_z_m": round(mean_z, 4),
                "min_stability_margin_m": round(min_margin, 4) if math.isfinite(min_margin) else None,
                "mean_stability_margin_m": round(mean_margin, 4) if math.isfinite(mean_margin) else None,
                "contact_sample_count": len(ct_rows),
                "all_4_feet_active": all_4_feet_active,
                "per_leg_contact_samples": per_leg_contact_samples,
                "per_leg_contact_duty": per_leg_contact_duty,
                "early_touchdown_events": total_early,
                "late_touchdown_events": total_late,
                "per_leg_early_events": per_leg_early_events,
                "per_leg_late_events": per_leg_late_events,
            },
        }
    except Exception as exc:
        return {
            "world": world,
            "error": str(exc),
            "sim_log_tail": list(sim_logs)[-40:],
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
# 3-Panel Publication-Grade Terrain-Adaptation Plot
# =============================================================================


def _contact_spans(t_ct: Sequence[float], flags: Sequence[bool]) -> List[Tuple[float, float]]:
    """Convert boolean contact timeline into (t_start, duration) horizontal bar spans."""
    spans: List[Tuple[float, float]] = []
    if not t_ct or not flags:
        return spans
    in_run = False
    t_start = t_ct[0]
    for i, flag in enumerate(flags):
        if flag and not in_run:
            in_run = True
            t_start = t_ct[i]
        elif not flag and in_run:
            in_run = False
            dur = max(t_ct[i] - t_start, 0.01)
            spans.append((t_start, dur))
    if in_run:
        dur = max(t_ct[-1] - t_start, 0.01)
        spans.append((t_start, dur))
    return spans


def generate_phase10_plot(
    obs_res: Dict[str, Any],
    uneven_res: Dict[str, Any],
    plot_path: Path,
) -> None:
    """Generate clean 3-panel Phase 10 terrain-adaptation & contact-reflex figure."""
    plot_path.parent.mkdir(parents=True, exist_ok=True)
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(13.2, 11.0), dpi=175)
    fig.patch.set_facecolor("#FFFFFF")

    # ------------------------------------------------------------------
    # Panel 1: `obstacles` Torso Height, Roll/Pitch & Forward Travel
    # ------------------------------------------------------------------
    if "t_gt" in obs_res:
        t = obs_res["t_gt"]
        m = obs_res["metrics"]
        ax1_r = ax1.twinx()

        l1, = ax1.plot(t, obs_res["roll_deg"], color="#1971C2", lw=1.8, label="Roll (deg)")
        l2, = ax1.plot(t, obs_res["pitch_deg"], color="#D9480F", lw=1.8, label="Pitch (deg)")
        ax1.axhline(MAX_ABS_ROLL_DEG, color="#E03131", ls=":", lw=1.0, alpha=0.65)
        ax1.axhline(-MAX_ABS_ROLL_DEG, color="#E03131", ls=":", lw=1.0, alpha=0.65)

        l3, = ax1_r.plot(t, obs_res["z_m"], color="#2B8A3E", lw=2.0, ls="--", label="Torso Z (m)")
        l4, = ax1_r.plot(t, obs_res["x_m"], color="#5F3DC4", lw=1.8, ls="-.", label="Forward X (m)")

        ax1.set_ylabel("Attitude (deg)", fontsize=9.5, fontweight="bold")
        ax1_r.set_ylabel("Position X / Z (m)", fontsize=9.5, fontweight="bold", color="#2B8A3E")
        ax1.text(
            0.988, 0.93,
            f"dx = {m['dx_travel_m']:.2f} m | min Z = {m['min_z_m']:.3f} m | "
            f"max|R/P| = {m['max_abs_roll_deg']:.1f}/{m['max_abs_pitch_deg']:.1f} deg | "
            f"Early/Late = {m['early_touchdown_events']}/{m['late_touchdown_events']}",
            transform=ax1.transAxes, ha="right", va="top",
            fontsize=8.3, fontweight="bold", color="#1864AB",
            bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#74C0FC", alpha=0.95),
        )
        lines = [l1, l2, l3, l4]
        ax1.legend(lines, [ln.get_label() for ln in lines], loc="lower left", fontsize=8.1, ncol=4)
    ax1.set_title(
        "1. Discrete Slats Traversal (world:=obstacles, 14/20 mm slats) — Attitude, Height & Progress",
        fontsize=10.6, fontweight="bold", pad=6,
    )
    ax1.set_xlabel("Traversal Sim Time (s)", fontsize=9.0)
    ax1.grid(True, ls=":", alpha=0.55)

    # ------------------------------------------------------------------
    # Panel 2: `uneven` Torso Attitude & Live Support Polygon Stability Margin
    # ------------------------------------------------------------------
    if "t_gt" in uneven_res:
        t = uneven_res["t_gt"]
        m = uneven_res["metrics"]
        ax2_r = ax2.twinx()

        l1, = ax2.plot(t, uneven_res["roll_deg"], color="#1971C2", lw=1.8, label="Roll (deg)")
        l2, = ax2.plot(t, uneven_res["pitch_deg"], color="#D9480F", lw=1.8, label="Pitch (deg)")
        l3, = ax2_r.plot(
            uneven_res["t_st"],
            [v * 1000.0 for v in uneven_res["margin_m"]],
            color="#0B7285", lw=1.9, ls="--", label="Stability Margin (mm)",
        )
        ax2_r.axhline(0.0, color="#868E96", ls=":", lw=1.0, alpha=0.7)

        ax2.set_ylabel("Attitude (deg)", fontsize=9.5, fontweight="bold")
        ax2_r.set_ylabel("Support Margin (mm)", fontsize=9.5, fontweight="bold", color="#0B7285")
        mean_m_str = (
            f"{m['mean_stability_margin_m'] * 1000.0:.1f} mm"
            if m["mean_stability_margin_m"] is not None
            else "N/A"
        )
        ax2.text(
            0.988, 0.93,
            f"dx = {m['dx_travel_m']:.2f} m | min Z = {m['min_z_m']:.3f} m | "
            f"mean Margin = {mean_m_str} | "
            f"Early/Late = {m['early_touchdown_events']}/{m['late_touchdown_events']}",
            transform=ax2.transAxes, ha="right", va="top",
            fontsize=8.3, fontweight="bold", color="#0B7285",
            bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#66D9E8", alpha=0.95),
        )
        lines = [l1, l2, l3]
        ax2.legend(lines, [ln.get_label() for ln in lines], loc="lower left", fontsize=8.1, ncol=3)
    ax2.set_title(
        "2. Uneven Cobble Field (world:=uneven, 10-25 mm slabs) — Torso Attitude & Support Polygon Margin",
        fontsize=10.6, fontweight="bold", pad=6,
    )
    ax2.set_xlabel("Traversal Sim Time (s)", fontsize=9.0)
    ax2.grid(True, ls=":", alpha=0.55)

    # ------------------------------------------------------------------
    # Panel 3: Live 4-Foot `/quadruped/foot_contacts` Raster + Reflex Events
    # ------------------------------------------------------------------
    raster_src = obs_res if "t_ct" in obs_res else uneven_res
    if "t_ct" in raster_src:
        t_ct = raster_src["t_ct"]
        mat = raster_src["in_contact_matrix"]
        leg_colors = ("#1971C2", "#2F9E44", "#E8590C", "#7048E8")
        for leg_i in range(4):
            spans = _contact_spans(t_ct, mat[leg_i])
            if spans:
                ax3.broken_barh(
                    spans,
                    (leg_i - 0.30, 0.60),
                    facecolors=leg_colors[leg_i],
                    alpha=0.72,
                    edgecolors="none",
                )

        early_pts = raster_src.get("early_event_pts", [])
        late_pts = raster_src.get("late_event_pts", [])
        if early_pts:
            ax3.scatter(
                [p[0] for p in early_pts],
                [p[1] + 0.16 for p in early_pts],
                marker="^", s=42, color="#F59F00", edgecolors="#212529", lw=0.6,
                zorder=5, label=f"Early-Touchdown Arrest ({len(early_pts)})",
            )
        else:
            ax3.scatter([], [], marker="^", s=42, color="#F59F00", edgecolors="#212529",
                        label="Early-Touchdown Arrest (0)")
        if late_pts:
            ax3.scatter(
                [p[0] for p in late_pts],
                [p[1] - 0.16 for p in late_pts],
                marker="v", s=42, color="#E03131", edgecolors="#212529", lw=0.6,
                zorder=5, label=f"Late-Touchdown Step-Down ({len(late_pts)})",
            )
        else:
            ax3.scatter([], [], marker="v", s=42, color="#E03131", edgecolors="#212529",
                        label="Late-Touchdown Step-Down (0)")

        ax3.set_yticks([0, 1, 2, 3])
        ax3.set_yticklabels(["FL (0)", "FR (1)", "RL (2)", "RR (3)"], fontsize=9.2, fontweight="bold")
        ax3.set_ylim(-0.6, 3.6)
        ax3.legend(loc="upper right", fontsize=8.3, ncol=2, framealpha=0.95)
        src_name = raster_src.get("world", "obstacles")
        ax3.set_title(
            f"3. Live 4-Foot /quadruped/foot_contacts Stance Raster & Reflex Triggers (world:={src_name})",
            fontsize=10.6, fontweight="bold", pad=6,
        )
    ax3.set_xlabel("Traversal Sim Time (s)", fontsize=9.5, fontweight="bold")
    ax3.set_ylabel("Leg", fontsize=9.5, fontweight="bold")
    ax3.grid(True, axis="x", ls=":", alpha=0.55)

    fig.suptitle(
        "Dingo-X Phase 10 — Proprioceptive Contact Reflexes & Rough-Terrain Validation (Gazebo Fortress)",
        fontsize=12.8,
        fontweight="bold",
        y=0.988,
    )
    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.965])
    plt.savefig(plot_path)
    plt.close(fig)


# =============================================================================
# Main Orchestrator & CLI
# =============================================================================


def _evaluate_trial(name: str, res: Dict[str, Any]) -> CheckResult:
    if "error" in res:
        return CheckResult(name, "FAIL", f"Trial error ({res.get('world')}): {res['error']}")

    m = res["metrics"]
    ok_dx = m["dx_travel_m"] > MIN_FORWARD_PROGRESS_M
    ok_feet = bool(m["all_4_feet_active"])
    ok_roll = m["max_abs_roll_deg"] < MAX_ABS_ROLL_DEG
    ok_pitch = m["max_abs_pitch_deg"] < MAX_ABS_PITCH_DEG
    ok_z = m["min_z_m"] > MIN_TORSO_Z_M
    passed = ok_dx and ok_feet and ok_roll and ok_pitch and ok_z

    detail = (
        f"dx={m['dx_travel_m']:.3f} m (>{MIN_FORWARD_PROGRESS_M:.2f}), "
        f"4-feet-active={ok_feet}, "
        f"max|roll|={m['max_abs_roll_deg']:.2f} deg (<{MAX_ABS_ROLL_DEG:.0f}), "
        f"max|pitch|={m['max_abs_pitch_deg']:.2f} deg (<{MAX_ABS_PITCH_DEG:.0f}), "
        f"min_z={m['min_z_m']:.3f} m (>{MIN_TORSO_Z_M:.2f}), "
        f"early={m['early_touchdown_events']}, late={m['late_touchdown_events']}"
    )
    return CheckResult(name, "PASS" if passed else "FAIL", detail, m)


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run Phase 10 live Gazebo Fortress terrain-adaptation validation."
    )
    parser.add_argument("--workspace", type=Path, default=DEFAULT_WORKSPACE)
    parser.add_argument("--report", type=Path, default=None)
    parser.add_argument("--plot", type=Path, default=None)
    parser.add_argument(
        "--gait",
        choices=("trot", "crawl"),
        default="trot",
        help="Locomotion gait mode for terrain traversal (default: trot).",
    )
    parser.add_argument("--vx", type=float, default=0.12, help="Forward velocity command (m/s).")
    parser.add_argument("--settle-s", type=float, default=4.0, help="Initial controller settle (s).")
    parser.add_argument("--walk-s", type=float, default=7.0, help="Active terrain traversal duration (s).")
    parser.add_argument("--wait-timeout", type=float, default=45.0, help="Startup wait timeout (s).")
    parser.add_argument("--stage-timeout", type=float, default=120.0, help="Per-stage wall timeout (s).")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    ws = args.workspace.resolve()
    report_path = args.report or (ws / "docs" / "validation" / "phase10_terrain_report.json")
    plot_path = args.plot or (ws / "docs" / "validation" / "phase10_terrain_adaptation.png")
    gait_mode = MODE_TROT if args.gait == "trot" else MODE_CRAWL

    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(_signum, _frame):
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _handle_sigterm)

    try:
        obs_res = _run_terrain_trial(
            world="obstacles",
            gait_mode=gait_mode,
            vx_mps=args.vx,
            settle_s=args.settle_s,
            walk_s=args.walk_s,
            wait_timeout_s=args.wait_timeout,
            stage_wall_timeout_s=args.stage_timeout,
        )
        uneven_res = _run_terrain_trial(
            world="uneven",
            gait_mode=gait_mode,
            vx_mps=args.vx,
            settle_s=args.settle_s,
            walk_s=args.walk_s,
            wait_timeout_s=args.wait_timeout,
            stage_wall_timeout_s=args.stage_timeout,
        )

        checks = [
            _evaluate_trial("obstacles_slats_traversal", obs_res),
            _evaluate_trial("uneven_cobbles_traversal", uneven_res),
        ]

        generate_phase10_plot(obs_res, uneven_res, plot_path)

        all_pass = all(c.status == "PASS" for c in checks) and len(checks) == 2
        report = {
            "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "phase": 10,
            "suite": "terrain_adaptation_and_contact_reflexes",
            "overall_status": "PASS" if all_pass else "FAIL",
            "plot_path": str(plot_path),
            "checks": [c.to_dict() for c in checks],
        }
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

        print("\n=== Phase 10 Live Terrain Adaptation Summary ===")
        for c in checks:
            print(f"  [{c.status}] {c.name}: {c.detail}")
        print(f"Report: {report_path}")
        print(f"Plot:   {plot_path}")
        return 0 if all_pass else 1
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == "__main__":
    sys.exit(main())
