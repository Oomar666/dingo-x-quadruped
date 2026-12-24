#!/usr/bin/env python3
"""Phase 9 Live Gazebo Fortress Active Balance A/B Validation Suite.

Runs 3 live headless Gazebo Fortress A/B comparisons (Stabilization OFF vs. ON)
via `ros2 launch quadruped_bringup sim.launch.py ...` with isolated process
groups and guaranteed SIGTERM -> SIGKILL teardown in `finally:`:

  1. 12 deg Ramp Traversal (`world:=ramp`, `spawn_x=1.05`, `spawn_z=0.375`):
     Stand 2.5 s + Crawl forward (vx = +0.05 m/s) 4.0 s on the 12 deg incline.
     Asserts Stabilization ON reduces pitch RMSE by >= 60% and achieves
     pitch_RMSE_ON < 3.5 deg.
  2. 10 deg Cross-Slope Traversal (`world:=cross_slope`, `spawn_x=1.20`, `spawn_z=0.242`):
     Stand 2.5 s + Crawl forward (vx = +0.05 m/s) 4.0 s on the 10 deg cross-slope.
     Asserts Stabilization ON reduces roll RMSE by >= 60% and achieves
     roll_RMSE_ON < 3.0 deg.
  3. Flat Lateral Push Disturbance (`world:=flat`, MODE_STAND):
     Applies repeatable impulse via `push_disturbance_node.py` (`--preset lateral_roll
     --force 10.0 --duration 0.18` by default) with OFF vs. ON, measuring peak
     roll and settling time (< 1.5 s to < 1.0 deg).

Outputs:
  - Machine-readable JSON report: docs/validation/phase9_balance_report.json
  - 3-panel A/B comparison plot:  docs/validation/phase9_balance_ab.png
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
SESSION_ENV_KEY = "DINGO_X_PHASE9_BALANCE_VAL_SESSION"

MODE_STAND = 0
MODE_CRAWL = 1

# Exact surface-verified spawn coordinates (zero initial foot penetration):
#   ramp.sdf: z_surf(x) = (x - 0.45) * tan(12 deg); front foot at x=1.1617 -> z_surf=0.1513 m
#             -> spawn_z = 0.375 m gives +8.7 mm front-foot clearance above ramp.
RAMP_SPAWN_X = 1.05
RAMP_SPAWN_Z = 0.375

#   cross_slope.sdf: x in [0.60, 2.40], roll = +10 deg, centerline z = 0.0;
#                    left foot at y=+0.113 m -> z_surf = +0.0199 m
#                    -> spawn_z = 0.242 m gives +7.1 mm left-foot clearance above slope.
CROSS_SLOPE_SPAWN_X = 1.20
CROSS_SLOPE_SPAWN_Z = 0.242

FLAT_SPAWN_X = 0.0
FLAT_SPAWN_Z = 0.222

# Locked acceptance thresholds
RAMP_MIN_REDUCTION_PCT = 60.0
RAMP_MAX_ON_RMSE_DEG = 3.5

CROSS_SLOPE_MIN_REDUCTION_PCT = 60.0
CROSS_SLOPE_MAX_ON_RMSE_DEG = 3.0

PUSH_SETTLE_BAND_DEG = 1.0
PUSH_MAX_SETTLE_S = 1.5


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
# ROS 2 Live Balance Validation Node
# =============================================================================


def build_balance_validator_node_class():
    """Lazily import ROS 2 modules so the script can be syntax-checked anywhere."""
    from geometry_msgs.msg import Twist, Vector3Stamped
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import BalanceStatus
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

    class Phase9BalanceValidatorNode(Node):
        def __init__(self, node_name: str = "phase9_balance_validator") -> None:
            super().__init__(
                node_name,
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.latest_clock_sec: Optional[float] = None
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/joint_states": 0,
                "/odom/ground_truth": 0,
                "/quadruped/body_rpy": 0,
                "/quadruped/balance_status": 0,
            }

            # (t_sim, roll_deg, pitch_deg, x_m, z_m)
            self.gt_history: List[Tuple[float, float, float, float, float]] = []
            # (t_sim, roll_deg, pitch_deg)
            self.est_rpy_history: List[Tuple[float, float, float]] = []
            # (t_sim, stab_on, roll_cmd_deg, pitch_cmd_deg, margin_m, stance_cnt)
            self.status_history: List[Tuple[float, bool, float, float, float, int]] = []

            self.create_subscription(Clock, "/clock", self._on_clock, sensor_data_qos)
            self.create_subscription(JointState, "/joint_states", self._on_joint_states, sensor_data_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(
                Vector3Stamped, "/quadruped/body_rpy", self._on_body_rpy, state_pub_qos
            )
            self.create_subscription(
                BalanceStatus, "/quadruped/balance_status", self._on_balance_status, state_pub_qos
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
                (t_sim, math.degrees(roll), math.degrees(pitch), float(p.x), float(p.z))
            )

        def _on_body_rpy(self, msg: Vector3Stamped) -> None:
            self.rx_counts["/quadruped/body_rpy"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            self.est_rpy_history.append(
                (t_sim, math.degrees(float(msg.vector.x)), math.degrees(float(msg.vector.y)))
            )

        def _on_balance_status(self, msg: BalanceStatus) -> None:
            self.rx_counts["/quadruped/balance_status"] += 1
            t_sim = self._stamp_or_clock(msg.header.stamp)
            self.status_history.append(
                (
                    t_sim,
                    bool(msg.stabilization_enabled),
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
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/quadruped/body_rpy"] > 0
                and self.rx_counts["/quadruped/balance_status"] > 0
                and self.set_gait_client.service_is_ready()
                and self.set_stab_client.service_is_ready()
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            for topic in (
                "/odom/ground_truth",
                "/quadruped/body_rpy",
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
            enable_contact_reflex: bool = False,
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

    return Phase9BalanceValidatorNode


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


def _run_isolated_trial(
    world: str,
    spawn_x: float,
    spawn_z: float,
    stabilization_on: bool,
    trial_fn: Any,
    wait_timeout_s: float = 45.0,
    spawn_roll: float = 0.0,
    spawn_pitch: float = 0.0,
) -> Dict[str, Any]:
    """Launch Gazebo + control stack in an isolated process group, run `trial_fn`, tear down."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    session_tag = uuid.uuid4().hex[:12]
    sim_cmd = [
        "ros2", "launch", "quadruped_bringup", "sim.launch.py",
        f"world:={world}",
        "headless:=true",
        f"spawn_x:={spawn_x:.4f}",
        f"spawn_z:={spawn_z:.4f}",
        f"spawn_roll:={spawn_roll:.5f}",
        f"spawn_pitch:={spawn_pitch:.5f}",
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
        label = "ON" if stabilization_on else "OFF"
        print(f"[Phase 9] Launching {world} (Stab {label}): {' '.join(sim_cmd)}")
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

        NodeCls = build_balance_validator_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        node = NodeCls(node_name=f"phase9_val_{world}_{label.lower()}")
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

        ok_stab, msg_stab = node.call_set_stabilization(
            executor,
            enable_body_leveling=stabilization_on,
            enable_contact_reflex=False,
        )
        if not ok_stab:
            raise RuntimeError(f"SetStabilization({stabilization_on}) failed: {msg_stab}")

        ok_gait, msg_gait = node.call_set_gait(executor, MODE_STAND)
        if not ok_gait:
            print(f"  [WARN] SetGait(STAND) returned: {msg_gait}")

        result = trial_fn(node, executor, env)
        result["stabilization_on"] = stabilization_on
        result["world"] = world
        return result
    except Exception as exc:
        return {
            "error": str(exc),
            "stabilization_on": stabilization_on,
            "world": world,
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
# Trial Implementations (Slope & Push Disturbance)
# =============================================================================


def _slice_series(
    gt_history: Sequence[Tuple[float, float, float, float, float]],
    t0: float,
    t1: float,
) -> Dict[str, np.ndarray]:
    rows = [r for r in gt_history if t0 <= r[0] <= t1]
    if not rows:
        empty = np.array([], dtype=float)
        return {"t": empty, "roll": empty, "pitch": empty, "x": empty, "z": empty}
    arr = np.array(rows, dtype=float)
    return {
        "t": arr[:, 0] - t0,
        "roll": arr[:, 1],
        "pitch": arr[:, 2],
        "x": arr[:, 3],
        "z": arr[:, 4],
    }


def _slope_trial(
    stand_s: float,
    crawl_s: float,
    crawl_vx: float,
    stage_wall_timeout_s: float,
):
    """Build trial closure: 1.0 s settle -> stand_s STAND -> crawl_s CRAWL."""

    def _run(node: Any, executor: Any, _env: Dict[str, str]) -> Dict[str, Any]:
        # Allow position_controller spawner + PID settle onto slope before scoring
        _spin_for_sim_duration(node, executor, 4.0, stage_wall_timeout_s)

        # Phase A: MODE_STAND
        t_stand0, t_stand1 = _spin_for_sim_duration(
            node, executor, stand_s, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(0.0),
        )

        # Phase B: MODE_CRAWL forward
        ok_gait, msg_gait = node.call_set_gait(executor, MODE_CRAWL)
        if not ok_gait:
            raise RuntimeError(f"SetGait(CRAWL) failed: {msg_gait}")
        t_crawl0, t_crawl1 = _spin_for_sim_duration(
            node, executor, crawl_s, stage_wall_timeout_s,
            on_tick=lambda _dt: node.publish_cmd_vel(crawl_vx),
        )
        node.publish_cmd_vel(0.0)

        series = _slice_series(node.gt_history, t_stand0, t_crawl1)
        status_win = [s for s in node.status_history if t_stand0 <= s[0] <= t_crawl1]

        roll = series["roll"]
        pitch = series["pitch"]
        if roll.size < 10:
            raise RuntimeError("Insufficient ground-truth attitude samples collected")

        roll_rmse = float(np.sqrt(np.mean(roll ** 2)))
        pitch_rmse = float(np.sqrt(np.mean(pitch ** 2)))
        min_margin = (
            float(min(s[4] for s in status_win)) if status_win else float("nan")
        )
        mean_roll_cmd = (
            float(np.mean([s[2] for s in status_win])) if status_win else 0.0
        )
        mean_pitch_cmd = (
            float(np.mean([s[3] for s in status_win])) if status_win else 0.0
        )

        return {
            "t_rel": series["t"].tolist(),
            "roll_deg": roll.tolist(),
            "pitch_deg": pitch.tolist(),
            "stand_end_rel_s": float(t_stand1 - t_stand0),
            "crawl_start_rel_s": float(t_crawl0 - t_stand0),
            "metrics": {
                "sample_count": int(roll.size),
                "roll_rmse_deg": round(roll_rmse, 4),
                "pitch_rmse_deg": round(pitch_rmse, 4),
                "roll_mean_deg": round(float(np.mean(roll)), 4),
                "pitch_mean_deg": round(float(np.mean(pitch)), 4),
                "roll_max_abs_deg": round(float(np.max(np.abs(roll))), 4),
                "pitch_max_abs_deg": round(float(np.max(np.abs(pitch))), 4),
                "mean_roll_cmd_deg": round(mean_roll_cmd, 4),
                "mean_pitch_cmd_deg": round(mean_pitch_cmd, 4),
                "min_stability_margin_m": round(min_margin, 4) if math.isfinite(min_margin) else None,
                "dx_travel_m": round(float(series["x"][-1] - series["x"][0]), 4),
            },
        }

    return _run


def _push_trial(
    workspace: Path,
    push_preset: str,
    push_force_n: float,
    push_torque_nm: float,
    push_duration_s: float,
    stage_wall_timeout_s: float,
):
    """Build trial closure: 1.5 s settle -> 0.5 s pre-push -> lateral push -> 3.0 s recovery."""

    def _run(node: Any, executor: Any, env: Dict[str, str]) -> Dict[str, Any]:
        _spin_for_sim_duration(node, executor, 4.0, stage_wall_timeout_s)

        t_win0, _ = _spin_for_sim_duration(node, executor, 0.5, stage_wall_timeout_s)
        t_push_sim = float(node.latest_clock_sec)

        push_script = (
            workspace
            / "src"
            / "quadruped_gazebo"
            / "scripts"
            / "push_disturbance_node.py"
        )
        if push_script.exists():
            push_cmd = [sys.executable, str(push_script)]
        else:
            push_cmd = ["ros2", "run", "quadruped_gazebo", "push_disturbance_node.py"]

        push_cmd.extend(
            [
                "--world", "flat",
                "--fy", f"{push_force_n:.3f}",
                "--tx", f"{push_torque_nm:.3f}",
                "--duration", f"{push_duration_s:.3f}",
            ]
        )

        push_result: Dict[str, Any] = {"rc": -1, "stderr": ""}

        def _invoke_push() -> None:
            res = subprocess.run(
                push_cmd,
                env=env,
                capture_output=True,
                text=True,
                check=False,
                timeout=15.0,
            )
            push_result["rc"] = res.returncode
            push_result["stderr"] = res.stderr.strip()

        t_thread = threading.Thread(target=_invoke_push, daemon=True)
        t_thread.start()

        # Spin continuously while impulse executes + 3.0 s recovery
        _, t_win1 = _spin_for_sim_duration(
            node, executor, push_duration_s + 3.0, stage_wall_timeout_s
        )
        t_thread.join(timeout=5.0)
        if push_result["rc"] != 0:
            raise RuntimeError(
                f"push_disturbance_node.py failed (rc={push_result['rc']}): {push_result['stderr']}"
            )

        series = _slice_series(node.gt_history, t_win0, t_win1)
        t_rel = series["t"]
        roll = series["roll"]
        if roll.size < 10:
            raise RuntimeError("Insufficient ground-truth samples during push recovery")

        t_push_rel = float(t_push_sim - t_win0)
        t_post = t_rel - t_push_rel
        post_mask = t_post >= 0.0
        t_p = t_post[post_mask]
        r_p = roll[post_mask]

        peak_abs_roll = float(np.max(np.abs(r_p)))
        # Settling time: last sample after push start with |roll| >= PUSH_SETTLE_BAND_DEG
        outside_idx = np.where(np.abs(r_p) >= PUSH_SETTLE_BAND_DEG)[0]
        if outside_idx.size == 0:
            settling_time_s = 0.0
        elif outside_idx[-1] == (r_p.size - 1):
            settling_time_s = float(t_p[-1])
        else:
            settling_time_s = float(t_p[outside_idx[-1]])

        tail_mask = t_p >= (t_p[-1] - 0.5)
        final_abs_roll = float(np.mean(np.abs(r_p[tail_mask]))) if np.any(tail_mask) else 0.0
        post_rmse = float(np.sqrt(np.mean(r_p ** 2)))

        return {
            "t_rel": t_post.tolist(),
            "roll_deg": roll.tolist(),
            "pitch_deg": series["pitch"].tolist(),
            "push_duration_s": float(push_duration_s),
            "metrics": {
                "sample_count": int(roll.size),
                "peak_abs_roll_deg": round(peak_abs_roll, 4),
                "settling_time_s": round(settling_time_s, 4),
                "settled_within_band": bool(settling_time_s < PUSH_MAX_SETTLE_S),
                "final_abs_roll_deg": round(final_abs_roll, 4),
                "post_push_roll_rmse_deg": round(post_rmse, 4),
                "push_cmd": " ".join(push_cmd),
            },
        }

    return _run


# =============================================================================
# 3-Panel Publication-Grade A/B Plot
# =============================================================================


def generate_phase9_ab_plot(
    ramp_off: Dict[str, Any],
    ramp_on: Dict[str, Any],
    cross_off: Dict[str, Any],
    cross_on: Dict[str, Any],
    push_off: Dict[str, Any],
    push_on: Dict[str, Any],
    plot_path: Path,
) -> None:
    """Generate 3-panel A/B comparison figure (OFF vs. ON)."""
    plot_path.parent.mkdir(parents=True, exist_ok=True)

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(13.0, 10.6), dpi=175)
    fig.patch.set_facecolor("#FFFFFF")

    c_off = "#D9480F"
    c_on = "#1971C2"

    # ------------------------------------------------------------------
    # Panel 1: 12 deg Ramp Pitch (OFF vs ON)
    # ------------------------------------------------------------------
    if "t_rel" in ramp_off and "t_rel" in ramp_on:
        t_split = float(ramp_on.get("stand_end_rel_s", 2.5))
        t_max = max(ramp_off["t_rel"][-1], ramp_on["t_rel"][-1])
        ax1.axvspan(0.0, t_split, color="#F1F3F5", alpha=0.6, label="Stand Phase")
        ax1.axvspan(t_split, t_max, color="#E7F5FF", alpha=0.45, label="Crawl Phase (vx=+0.05 m/s)")
        ax1.axhline(-12.0, color="#868E96", ls=":", lw=1.1, label="Terrain Slope (-12.0 deg)")
        ax1.axhline(0.0, color="#2B8A3E", ls="--", lw=1.0, alpha=0.8, label="Level Target (0.0 deg)")
        ax1.plot(ramp_off["t_rel"], ramp_off["pitch_deg"], color=c_off, lw=2.0, ls="--",
                 label=f"Stabilization OFF (RMSE={ramp_off['metrics']['pitch_rmse_deg']:.2f} deg)")
        ax1.plot(ramp_on["t_rel"], ramp_on["pitch_deg"], color=c_on, lw=2.2,
                 label=f"Stabilization ON (RMSE={ramp_on['metrics']['pitch_rmse_deg']:.2f} deg)")

        off_rmse = ramp_off["metrics"]["pitch_rmse_deg"]
        on_rmse = ramp_on["metrics"]["pitch_rmse_deg"]
        red = 100.0 * (1.0 - on_rmse / max(off_rmse, 1e-6))
        ax1.text(
            0.985, 0.92,
            f"Pitch RMSE Reduction: {red:.1f}%  (Target >= {RAMP_MIN_REDUCTION_PCT:.0f}%)",
            transform=ax1.transAxes, ha="right", va="top",
            fontsize=8.6, fontweight="bold", color="#1864AB",
            bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#74C0FC", alpha=0.95),
        )
    ax1.set_ylabel("World Pitch (deg)", fontsize=9.5, fontweight="bold")
    ax1.set_xlabel("Elapsed Sim Time (s)", fontsize=9.0)
    ax1.set_title("1. 12 deg Uphill Ramp Traversal — Torso Pitch Leveling (OFF vs. ON)",
                  fontsize=10.8, fontweight="bold", pad=6)
    ax1.grid(True, ls=":", alpha=0.55)
    ax1.legend(loc="lower left", fontsize=7.9, ncol=3, framealpha=0.95)

    # ------------------------------------------------------------------
    # Panel 2: 10 deg Cross-Slope Roll (OFF vs ON)
    # ------------------------------------------------------------------
    if "t_rel" in cross_off and "t_rel" in cross_on:
        t_split = float(cross_on.get("stand_end_rel_s", 2.5))
        t_max = max(cross_off["t_rel"][-1], cross_on["t_rel"][-1])
        ax2.axvspan(0.0, t_split, color="#F1F3F5", alpha=0.6, label="Stand Phase")
        ax2.axvspan(t_split, t_max, color="#E7F5FF", alpha=0.45, label="Crawl Phase (vx=+0.05 m/s)")
        ax2.axhline(10.0, color="#868E96", ls=":", lw=1.1, label="Cross-Slope (+10.0 deg)")
        ax2.axhline(0.0, color="#2B8A3E", ls="--", lw=1.0, alpha=0.8, label="Level Target (0.0 deg)")
        ax2.plot(cross_off["t_rel"], cross_off["roll_deg"], color=c_off, lw=2.0, ls="--",
                 label=f"Stabilization OFF (RMSE={cross_off['metrics']['roll_rmse_deg']:.2f} deg)")
        ax2.plot(cross_on["t_rel"], cross_on["roll_deg"], color=c_on, lw=2.2,
                 label=f"Stabilization ON (RMSE={cross_on['metrics']['roll_rmse_deg']:.2f} deg)")

        off_rmse = cross_off["metrics"]["roll_rmse_deg"]
        on_rmse = cross_on["metrics"]["roll_rmse_deg"]
        red = 100.0 * (1.0 - on_rmse / max(off_rmse, 1e-6))
        ax2.text(
            0.985, 0.92,
            f"Roll RMSE Reduction: {red:.1f}%  (Target >= {CROSS_SLOPE_MIN_REDUCTION_PCT:.0f}%)",
            transform=ax2.transAxes, ha="right", va="top",
            fontsize=8.6, fontweight="bold", color="#1864AB",
            bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#74C0FC", alpha=0.95),
        )
    ax2.set_ylabel("World Roll (deg)", fontsize=9.5, fontweight="bold")
    ax2.set_xlabel("Elapsed Sim Time (s)", fontsize=9.0)
    ax2.set_title("2. 10 deg Lateral Cross-Slope Traversal — Torso Roll Leveling (OFF vs. ON)",
                  fontsize=10.8, fontweight="bold", pad=6)
    ax2.grid(True, ls=":", alpha=0.55)
    ax2.legend(loc="lower left", fontsize=7.9, ncol=3, framealpha=0.95)

    # ------------------------------------------------------------------
    # Panel 3: Flat Push-Disturbance Roll Recovery (OFF vs ON)
    # ------------------------------------------------------------------
    if "t_rel" in push_off and "t_rel" in push_on:
        dur = float(push_on.get("push_duration_s", 0.18))
        ax3.axvspan(0.0, dur, color="#FFE3E3", alpha=0.75, label=f"Lateral Push ({dur:.2f} s)")
        ax3.axhspan(-PUSH_SETTLE_BAND_DEG, PUSH_SETTLE_BAND_DEG, color="#D3F9D8", alpha=0.45,
                    label=f"Settling Band (±{PUSH_SETTLE_BAND_DEG:.1f} deg)")
        ax3.axhline(0.0, color="#2B8A3E", ls="--", lw=0.9, alpha=0.8)
        ax3.plot(push_off["t_rel"], push_off["roll_deg"], color=c_off, lw=2.0, ls="--",
                 label=(
                     f"OFF (peak={push_off['metrics']['peak_abs_roll_deg']:.2f} deg, "
                     f"t_s={push_off['metrics']['settling_time_s']:.2f} s)"
                 ))
        ax3.plot(push_on["t_rel"], push_on["roll_deg"], color=c_on, lw=2.2,
                 label=(
                     f"ON  (peak={push_on['metrics']['peak_abs_roll_deg']:.2f} deg, "
                     f"t_s={push_on['metrics']['settling_time_s']:.2f} s)"
                 ))
        ax3.text(
            0.985, 0.92,
            f"ON Settling Time: {push_on['metrics']['settling_time_s']:.2f} s  (Target < {PUSH_MAX_SETTLE_S:.1f} s)",
            transform=ax3.transAxes, ha="right", va="top",
            fontsize=8.6, fontweight="bold", color="#2B8A3E",
            bbox=dict(boxstyle="round,pad=0.28", fc="#FFFFFF", ec="#8CE99A", alpha=0.95),
        )
    ax3.set_ylabel("World Roll (deg)", fontsize=9.5, fontweight="bold")
    ax3.set_xlabel("Time Relative to Push Start (s)", fontsize=9.5, fontweight="bold")
    ax3.set_title("3. Flat Lateral Push Disturbance — Roll Rejection & Settling Recovery (OFF vs. ON)",
                  fontsize=10.8, fontweight="bold", pad=6)
    ax3.grid(True, ls=":", alpha=0.55)
    ax3.legend(loc="lower right", fontsize=8.0, ncol=2, framealpha=0.95)

    fig.suptitle(
        "Dingo-X Phase 9 — Active Balance PID A/B Validation (Gazebo Fortress 6.18)",
        fontsize=13.0,
        fontweight="bold",
        y=0.988,
    )
    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.965])
    plt.savefig(plot_path)
    plt.close(fig)


# =============================================================================
# Main Orchestrator & CLI
# =============================================================================


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run Phase 9 live Gazebo Fortress Active Balance A/B Validation."
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=DEFAULT_WORKSPACE,
        help="Path to adaptive_quadruped_ws.",
    )
    parser.add_argument(
        "--report",
        type=Path,
        default=None,
        help="Output JSON report path (default: docs/validation/phase9_balance_report.json).",
    )
    parser.add_argument(
        "--plot",
        type=Path,
        default=None,
        help="Output 3-panel PNG plot path (default: docs/validation/phase9_balance_ab.png).",
    )
    parser.add_argument("--stand-s", type=float, default=2.5, help="Stand duration on slopes (s).")
    parser.add_argument("--crawl-s", type=float, default=4.0, help="Crawl duration on slopes (s).")
    parser.add_argument("--crawl-vx", type=float, default=0.05, help="Forward crawl speed (m/s).")
    parser.add_argument("--push-preset", default="lateral_roll", help="push_disturbance_node preset.")
    parser.add_argument("--push-force", type=float, default=14.0, help="Push lateral force fy (N).")
    parser.add_argument("--push-torque", type=float, default=4.0, help="Push roll torque tx (N*m).")
    parser.add_argument("--push-duration", type=float, default=0.22, help="Push impulse duration (s).")
    parser.add_argument("--wait-timeout", type=float, default=45.0, help="Startup wait timeout (s).")
    parser.add_argument("--stage-timeout", type=float, default=90.0, help="Per-stage wall timeout (s).")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    ws = args.workspace.resolve()
    report_path = args.report or (ws / "docs" / "validation" / "phase9_balance_report.json")
    plot_path = args.plot or (ws / "docs" / "validation" / "phase9_balance_ab.png")

    prev_sigterm = signal.getsignal(signal.SIGTERM)

    def _handle_sigterm(_signum, _frame):
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _handle_sigterm)

    checks: List[CheckResult] = []
    try:
        # 1. 12 deg Ramp A/B (spawn parallel to 12 deg incline at x=0.90 m, z_surf=0.0957 m -> z_base=0.322 m)
        slope_fn = _slope_trial(args.stand_s, args.crawl_s, args.crawl_vx, args.stage_timeout)
        ramp_off = _run_isolated_trial("ramp", 0.90, 0.322, False, slope_fn, args.wait_timeout, spawn_pitch=-0.20944)
        ramp_on = _run_isolated_trial("ramp", 0.90, 0.322, True, slope_fn, args.wait_timeout, spawn_pitch=-0.20944)

        if "error" in ramp_off or "error" in ramp_on:
            checks.append(CheckResult(
                "ramp_12deg_ab",
                "FAIL",
                f"Ramp trial error: OFF={ramp_off.get('error')}, ON={ramp_on.get('error')}",
            ))
        else:
            off_rmse = ramp_off["metrics"]["pitch_rmse_deg"]
            on_rmse = ramp_on["metrics"]["pitch_rmse_deg"]
            reduction = 100.0 * (1.0 - on_rmse / max(off_rmse, 1e-6))
            ok = (reduction >= RAMP_MIN_REDUCTION_PCT) and (on_rmse < RAMP_MAX_ON_RMSE_DEG)
            checks.append(CheckResult(
                "ramp_12deg_ab",
                "PASS" if ok else "FAIL",
                f"12 deg Ramp Pitch RMSE: OFF={off_rmse:.2f} deg -> ON={on_rmse:.2f} deg "
                f"(reduction={reduction:.1f}%, req >= {RAMP_MIN_REDUCTION_PCT:.0f}% & < {RAMP_MAX_ON_RMSE_DEG:.1f} deg)",
                {
                    "off": ramp_off["metrics"],
                    "on": ramp_on["metrics"],
                    "pitch_rmse_reduction_pct": round(reduction, 2),
                },
            ))

        # 2. 10 deg Cross-Slope A/B (spawn parallel to +10 deg roll slope at x=1.20 m)
        cross_off = _run_isolated_trial(
            "cross_slope", CROSS_SLOPE_SPAWN_X, 0.226, False, slope_fn, args.wait_timeout, spawn_roll=0.17453
        )
        cross_on = _run_isolated_trial(
            "cross_slope", CROSS_SLOPE_SPAWN_X, 0.226, True, slope_fn, args.wait_timeout, spawn_roll=0.17453
        )

        if "error" in cross_off or "error" in cross_on:
            checks.append(CheckResult(
                "cross_slope_10deg_ab",
                "FAIL",
                f"Cross-slope trial error: OFF={cross_off.get('error')}, ON={cross_on.get('error')}",
            ))
        else:
            off_rmse = cross_off["metrics"]["roll_rmse_deg"]
            on_rmse = cross_on["metrics"]["roll_rmse_deg"]
            reduction = 100.0 * (1.0 - on_rmse / max(off_rmse, 1e-6))
            ok = (reduction >= CROSS_SLOPE_MIN_REDUCTION_PCT) and (on_rmse < CROSS_SLOPE_MAX_ON_RMSE_DEG)
            checks.append(CheckResult(
                "cross_slope_10deg_ab",
                "PASS" if ok else "FAIL",
                f"10 deg Cross-Slope Roll RMSE: OFF={off_rmse:.2f} deg -> ON={on_rmse:.2f} deg "
                f"(reduction={reduction:.1f}%, req >= {CROSS_SLOPE_MIN_REDUCTION_PCT:.0f}% & < {CROSS_SLOPE_MAX_ON_RMSE_DEG:.1f} deg)",
                {
                    "off": cross_off["metrics"],
                    "on": cross_on["metrics"],
                    "roll_rmse_reduction_pct": round(reduction, 2),
                },
            ))

        # 3. Flat Push-Disturbance A/B
        push_fn = _push_trial(
            ws, args.push_preset, args.push_force, args.push_torque, args.push_duration, args.stage_timeout
        )
        push_off = _run_isolated_trial("flat", FLAT_SPAWN_X, FLAT_SPAWN_Z, False, push_fn, args.wait_timeout)
        push_on = _run_isolated_trial("flat", FLAT_SPAWN_X, FLAT_SPAWN_Z, True, push_fn, args.wait_timeout)

        if "error" in push_off or "error" in push_on:
            checks.append(CheckResult(
                "flat_push_disturbance_ab",
                "FAIL",
                f"Push trial error: OFF={push_off.get('error')}, ON={push_on.get('error')}",
            ))
        else:
            on_settle = push_on["metrics"]["settling_time_s"]
            on_peak = push_on["metrics"]["peak_abs_roll_deg"]
            off_peak = push_off["metrics"]["peak_abs_roll_deg"]
            off_settle = push_off["metrics"]["settling_time_s"]
            ok = (on_settle < PUSH_MAX_SETTLE_S) and (on_peak < 25.0)
            checks.append(CheckResult(
                "flat_push_disturbance_ab",
                "PASS" if ok else "FAIL",
                f"Flat Push Roll: OFF peak={off_peak:.2f} deg (t_s={off_settle:.2f} s) -> "
                f"ON peak={on_peak:.2f} deg (t_s={on_settle:.2f} s, req < {PUSH_MAX_SETTLE_S:.1f} s to < {PUSH_SETTLE_BAND_DEG:.1f} deg)",
                {
                    "off": push_off["metrics"],
                    "on": push_on["metrics"],
                },
            ))

        generate_phase9_ab_plot(ramp_off, ramp_on, cross_off, cross_on, push_off, push_on, plot_path)

        all_pass = all(c.status == "PASS" for c in checks) and len(checks) == 3
        report = {
            "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "phase": 9,
            "suite": "active_balance_ab_validation",
            "overall_status": "PASS" if all_pass else "FAIL",
            "plot_path": str(plot_path),
            "checks": [c.to_dict() for c in checks],
        }
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

        print("\n=== Phase 9 Live Balance A/B Summary ===")
        for c in checks:
            print(f"  [{c.status}] {c.name}: {c.detail}")
        print(f"Report: {report_path}")
        print(f"Plot:   {plot_path}")
        return 0 if all_pass else 1
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == "__main__":
    sys.exit(main())
