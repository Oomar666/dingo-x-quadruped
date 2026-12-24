#!/usr/bin/env python3
"""Phase 7 Gait Verification, Offline Trajectory Analysis & Live Gazebo Locomotion Suite.

Part 1 (Offline Kinematic & Gait Analysis + 3-Panel Plot):
  - Runs full Crawl (`vx=+0.06 m/s`) and Trot (`vx=+0.16 m/s`, `wz=+0.55 rad/s`) cycles
    plus smooth mode transitions (`STAND -> TROT -> CRAWL -> CROUCH -> STAND`) through
    `LegKinematics.solve_all_legs(...)` and `FourBarLinkage`.
  - Verifies 100% IK reachability, strict ROM compliance, joint angular speeds
    `max(|dq/dt|) <= 7.87 rad/s`, 4-bar transmission angles `35 deg <= gamma <= 145 deg`,
    Crawl 3-leg static stability margin `> 10 mm`, and smooth transition step jump `< 8 mm`.
  - Generates crisp 3-panel plot:
      docs/validation/phase7_gait_trajectories.png
      * Panel 1: Sagittal (X, Z) cycloidal foot trajectory loops (Trot vs. Crawl)
      * Panel 2: 4-leg gait contact phase diagram (FL/FR/RL/RR stance bars) +
                 Crawl CoM-inside-support-polygon margin vs. phase
      * Panel 3: Joint angles & angular velocities over 1 Trot cycle vs. +/-7.87 rad/s
                 STS3250 speed limit

Part 2 (Live Headless Gazebo Fortress 5-Scenario Locomotion Validation + 3-Panel Plot):
  - Enabled by default (`--with-gazebo`); pass `--offline-only` to skip simulation.
  - Launches `ros2 launch quadruped_bringup sim.launch.py world:=flat headless:=true`
    in an isolated process group with guaranteed SIGTERM -> SIGKILL cleanup in `finally:`.
  - Publishes `/cmd_vel` at 20 Hz (preventing dead-man timeout) and commands 5 scenarios
    via `/quadruped/set_gait`:
      1. Trot Forward       (MODE_TROT,  vx=+0.16 m/s, 6.0 s sim): dx > +0.35 m, upright
      2. Trot Backward      (MODE_TROT,  vx=-0.14 m/s, 4.0 s sim): dx < -0.20 m, upright
      3. Trot Turn-in-Place (MODE_TROT,  wz=+0.55 rad/s, 4.0 s sim): dyaw > +0.60 rad, upright
      4. Trot Walk-in-Place (MODE_TROT,  v=0, 2.5 s sim): diagonal cycling, |dx|,|dy| < 0.15 m
      5. Crawl Forward      (MODE_CRAWL, vx=+0.06 m/s, 6.0 s sim): dx > +0.12 m, low ripple
  - Saves quantitative JSON report to:
      docs/validation/phase7_gait_report.json
  - Generates crisp 3-panel live Gazebo locomotion plot:
      docs/validation/phase7_gazebo_locomotion.png
      * Panel 1: World X/Y & unwrapped Yaw across the 5 stages
      * Panel 2: Torso height z(t) & Roll/Pitch across the 5 stages
      * Panel 3: 4-foot Gazebo contact duty pattern (diagonal Trot vs. 3-leg Crawl)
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

# Ensure pure-Python packages are importable even before `colcon build`
DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")
for _pkg in ("quadruped_gait_controller", "quadruped_kinematics"):
    _p = DEFAULT_WORKSPACE / "src" / _pkg
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from quadruped_gait_controller import (  # noqa: E402
    GaitCommand,
    GaitConfig,
    GaitGenerator,
    GaitMode,
)
from quadruped_kinematics import (  # noqa: E402
    CANONICAL_JOINTS,
    LEG_NAMES,
    FourBarLinkage,
    FourBarParams,
    LegKinematics,
    RobotGeometry,
)

# Non-interactive Matplotlib backend safe for headless CI / SSH
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.gridspec as gridspec  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402


SESSION_ENV_KEY = "DINGO_X_PHASE7_VAL_SESSION"

# Gazebo contact timeout: if a foot contact sensor does not emit a non-empty contact
# message within this sim-time window, treat the foot as airborne (handles both
# continuous empty-list publishers and contact-only publishers in Gazebo Fortress).
CONTACT_HOLD_SIM_S = 0.035


@dataclass(frozen=True)
class LocomotionScenario:
    scenario_id: str
    label: str
    short_label: str
    mode: int  # 1=CRAWL, 2=TROT
    vx: float
    vy: float
    wz: float
    duration_sim_s: float
    max_roll_deg: float
    max_pitch_deg: float
    min_z_m: float


SCENARIOS: Tuple[LocomotionScenario, ...] = (
    LocomotionScenario(
        scenario_id="scenario_1_trot_forward",
        label="1. Trot Forward (vx=+0.16 m/s, 6.0 s)",
        short_label="1. Trot Fwd",
        mode=int(GaitMode.TROT),
        vx=+0.16,
        vy=0.0,
        wz=0.0,
        duration_sim_s=6.0,
        max_roll_deg=15.0,
        max_pitch_deg=15.0,
        min_z_m=0.15,
    ),
    LocomotionScenario(
        scenario_id="scenario_2_trot_backward",
        label="2. Trot Backward (vx=-0.14 m/s, 4.0 s)",
        short_label="2. Trot Bwd",
        mode=int(GaitMode.TROT),
        vx=-0.14,
        vy=0.0,
        wz=0.0,
        duration_sim_s=4.0,
        max_roll_deg=15.0,
        max_pitch_deg=15.0,
        min_z_m=0.15,
    ),
    LocomotionScenario(
        scenario_id="scenario_3_trot_turn",
        label="3. Trot Turn-in-Place (wz=+0.55 rad/s, 4.0 s)",
        short_label="3. Trot Turn",
        mode=int(GaitMode.TROT),
        vx=0.0,
        vy=0.0,
        wz=+0.55,
        duration_sim_s=4.0,
        max_roll_deg=15.0,
        max_pitch_deg=15.0,
        min_z_m=0.15,
    ),
    LocomotionScenario(
        scenario_id="scenario_4_trot_inplace",
        label="4. Trot Walk-in-Place (v=0, 2.5 s)",
        short_label="4. Walk-in-Place",
        mode=int(GaitMode.TROT),
        vx=0.0,
        vy=0.0,
        wz=0.0,
        duration_sim_s=2.5,
        max_roll_deg=15.0,
        max_pitch_deg=15.0,
        min_z_m=0.15,
    ),
    LocomotionScenario(
        scenario_id="scenario_5_crawl_forward",
        label="5. Crawl Forward (vx=+0.06 m/s, 6.0 s)",
        short_label="5. Crawl Fwd",
        mode=int(GaitMode.CRAWL),
        vx=+0.06,
        vy=0.0,
        wz=0.0,
        duration_sim_s=6.0,
        max_roll_deg=10.0,
        max_pitch_deg=10.0,
        min_z_m=0.17,
    ),
)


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


def signed_margin_to_convex_polygon(point_xy: np.ndarray, vertices_xy: np.ndarray) -> float:
    """Signed distance from `point_xy` to convex hull of `vertices_xy` (positive = inside)."""
    pts = np.asarray(vertices_xy, dtype=float)
    p = np.asarray(point_xy, dtype=float)
    if pts.shape[0] < 3:
        return -1.0

    centroid = np.mean(pts, axis=0)
    angles = np.arctan2(pts[:, 1] - centroid[1], pts[:, 0] - centroid[0])
    ordered = pts[np.argsort(angles)]

    n = ordered.shape[0]
    min_signed_dist = float("inf")
    for idx in range(n):
        a = ordered[idx]
        b = ordered[(idx + 1) % n]
        edge = b - a
        edge_len = float(np.hypot(edge[0], edge[1]))
        if edge_len < 1e-12:
            continue
        cross = edge[0] * (p[1] - a[1]) - edge[1] * (p[0] - a[0])
        signed_dist = float(cross / edge_len)
        if signed_dist < min_signed_dist:
            min_signed_dist = signed_dist
    return min_signed_dist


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
# Part 1: Offline Kinematic & Gait Analysis + 3-Panel Plot
# =============================================================================


def _simulate_steady_cycle(
    mode: GaitMode,
    cmd: GaitCommand,
    kin: LegKinematics,
    fb: FourBarLinkage,
    dt: float = 0.005,
) -> Dict[str, Any]:
    """Simulate 1 settle cycle + 1 measured cycle and evaluate IK, speeds, 4-bar, margin."""
    cfg = GaitConfig()
    gen = GaitGenerator(cfg)
    gen.set_mode(mode)

    freq = cfg.trot_freq_hz if mode == GaitMode.TROT else cfg.crawl_freq_hz
    period_s = 1.0 / freq
    n_settle = max(1, int(round(max(period_s, 0.6) / dt)))
    n_meas = max(1, int(round(period_s / dt)))

    for _ in range(n_settle):
        gen.step(dt, cmd)

    phases = np.empty(n_meas, dtype=float)
    times = np.arange(n_meas, dtype=float) * dt
    feet = np.empty((n_meas, 4, 3), dtype=float)
    in_stance = np.empty((n_meas, 4), dtype=bool)
    q_traj = np.empty((n_meas, 12), dtype=float)
    reachable = np.empty((n_meas, 4), dtype=bool)
    margins_m = np.empty(n_meas, dtype=float)
    gamma_min_deg = float("inf")
    gamma_max_deg = float("-inf")
    com_xy = np.array([0.0004, 0.0], dtype=float)

    for k in range(n_meas):
        out = gen.step(dt, cmd)
        phases[k] = out.cycle_phase
        feet[k] = out.foot_positions_body
        in_stance[k] = out.in_stance

        q_12, ok_4, _ = kin.solve_all_legs(out.foot_positions_body, body_pose=None)
        q_traj[k] = q_12
        reachable[k] = ok_4

        for leg_idx in range(4):
            g_deg = math.degrees(fb.transmission_angle(float(q_12[3 * leg_idx + 2])))
            gamma_min_deg = min(gamma_min_deg, g_deg)
            gamma_max_deg = max(gamma_max_deg, g_deg)

        if int(np.sum(out.in_stance)) >= 3:
            margins_m[k] = signed_margin_to_convex_polygon(
                com_xy, out.foot_positions_body[out.in_stance, :2]
            )
        else:
            margins_m[k] = 0.0

    # Periodic finite-difference joint velocities across the cycle
    dq_dt = np.gradient(q_traj, dt, axis=0)
    # Use interior / forward diff to avoid periodic wrap jump at endpoints
    dq_dt_diff = np.diff(q_traj, axis=0) / dt
    max_dq_dt = float(np.max(np.abs(dq_dt_diff)))

    # Sort cycle arrays by monotonically increasing phase [0, 1) for clean phase plotting
    order = np.argsort(phases)

    return {
        "cfg": cfg,
        "nom_feet": gen.nominal_feet_body,
        "period_s": period_s,
        "dt": dt,
        "times": times,
        "phases": phases,
        "phases_sorted": phases[order],
        "feet": feet,
        "in_stance": in_stance,
        "in_stance_sorted": in_stance[order],
        "q_traj": q_traj,
        "dq_dt": dq_dt,
        "max_dq_dt": max_dq_dt,
        "all_reachable": bool(np.all(reachable)),
        "margins_m": margins_m,
        "margins_sorted_m": margins_m[order],
        "min_margin_m": float(np.min(margins_m)),
        "gamma_min_deg": gamma_min_deg,
        "gamma_max_deg": gamma_max_deg,
    }


def generate_phase7_offline_plot(
    trot_data: Dict[str, Any],
    crawl_data: Dict[str, Any],
    plot_path: Path,
    vel_limit_rads: float = 7.87,
) -> None:
    """Generate crisp 3-panel offline gait analysis figure."""
    plot_path.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(18.8, 6.2), dpi=170)
    fig.patch.set_facecolor("#FFFFFF")

    outer = gridspec.GridSpec(1, 3, figure=fig, width_ratios=[1.05, 1.15, 1.15], wspace=0.26)

    # ------------------------------------------------------------------
    # Panel 1: Sagittal (X, Z) Cycloidal Foot Trajectory Loops (Trot vs Crawl)
    # ------------------------------------------------------------------
    ax1 = fig.add_subplot(outer[0, 0])
    ax1.set_facecolor("#FAFBFC")

    nom_fl_t = trot_data["nom_feet"][0]
    nom_fl_c = crawl_data["nom_feet"][0]

    # Relative to nominal foothold (mm) so both loops sit cleanly around (0, 0)
    t_x = (trot_data["feet"][:, 0, 0] - nom_fl_t[0]) * 1e3
    t_z = (trot_data["feet"][:, 0, 2] - nom_fl_t[2]) * 1e3
    c_x = (crawl_data["feet"][:, 0, 0] - nom_fl_c[0]) * 1e3
    c_z = (crawl_data["feet"][:, 0, 2] - nom_fl_c[2]) * 1e3

    # Close loops for clean visual continuity
    t_x_cl = np.append(t_x, t_x[0])
    t_z_cl = np.append(t_z, t_z[0])
    c_x_cl = np.append(c_x, c_x[0])
    c_z_cl = np.append(c_z, c_z[0])

    ax1.axhline(0.0, color="#495057", ls=":", lw=1.1, label="Ground Plane (z = z_nom = -201 mm)")
    ax1.plot(
        t_x_cl,
        t_z_cl,
        color="#1971C2",
        lw=2.5,
        label=f"Trot FL (vx=0.16 m/s, f=1.6 Hz, h=38 mm)",
    )
    ax1.plot(
        c_x_cl,
        c_z_cl,
        color="#D9480F",
        lw=2.3,
        ls="--",
        label=f"Crawl FL (vx=0.06 m/s, f=0.65 Hz, h=35 mm)",
    )

    # Mark swing apex and direction arrows on Trot loop
    t_sw_idx = np.where(~trot_data["in_stance"][:, 0])[0]
    if len(t_sw_idx) > 4:
        mid_sw = t_sw_idx[len(t_sw_idx) // 2]
        ax1.scatter([t_x[mid_sw]], [t_z[mid_sw]], color="#1971C2", s=48, zorder=6)
        ax1.annotate(
            "Swing (+X)",
            xy=(t_x[mid_sw] + 10.0, t_z[mid_sw] + 2.2),
            xytext=(t_x[mid_sw] - 36.0, t_z[mid_sw] + 2.2),
            arrowprops=dict(arrowstyle="->", color="#1971C2", lw=1.6),
            fontsize=8.2,
            fontweight="bold",
            color="#1971C2",
            va="center",
        )
    ax1.annotate(
        "Stance (-X)",
        xy=(-14.0, -4.0),
        xytext=(+12.0, -4.0),
        arrowprops=dict(arrowstyle="->", color="#343A40", lw=1.5),
        fontsize=8.2,
        fontweight="bold",
        color="#343A40",
        va="center",
    )

    ax1.set_xlabel("Sagittal Foot Offset ΔX from Nominal (mm)", fontsize=9.0, fontweight="bold")
    ax1.set_ylabel("Vertical Foot Lift ΔZ above z_nom (mm)", fontsize=9.0, fontweight="bold")
    ax1.set_xlim(-55, 55)
    ax1.set_ylim(-9, 54)
    ax1.grid(True, ls=":", alpha=0.55)
    ax1.legend(loc="upper right", fontsize=7.1, framealpha=0.95)
    ax1.set_title("1. Sagittal (X, Z) Cycloidal Foot Loops", fontsize=10.3, fontweight="bold", pad=8)

    # ------------------------------------------------------------------
    # Panel 2: Stacked 4-Leg Contact Phase Diagram + Crawl CoM Margin
    # ------------------------------------------------------------------
    gs_mid = gridspec.GridSpecFromSubplotSpec(
        2, 1, subplot_spec=outer[0, 1], height_ratios=[1.15, 0.95], hspace=0.30
    )
    ax2_top = fig.add_subplot(gs_mid[0, 0])
    ax2_bot = fig.add_subplot(gs_mid[1, 0], sharex=ax2_top)

    # Top sub-panel: 4-leg stance bars (Trot blue upper strips, Crawl orange lower strips)
    ph_t = trot_data["phases_sorted"]
    st_t = trot_data["in_stance_sorted"]
    ph_c = crawl_data["phases_sorted"]
    st_c = crawl_data["in_stance_sorted"]

    def _draw_stance_bars(ax, ph: np.ndarray, st_col: np.ndarray, y_center: float, height: float, color: str, label: Optional[str] = None) -> None:
        in_seg = False
        start_ph = 0.0
        first_bar = True
        for idx in range(len(ph)):
            if st_col[idx] and not in_seg:
                in_seg = True
                start_ph = float(ph[idx])
            elif (not st_col[idx]) and in_seg:
                in_seg = False
                end_ph = float(ph[idx])
                ax.barh(
                    y_center,
                    max(0.0, end_ph - start_ph),
                    left=start_ph,
                    height=height,
                    color=color,
                    alpha=0.85,
                    edgecolor="#FFFFFF",
                    linewidth=0.5,
                    label=label if first_bar else None,
                )
                first_bar = False
        if in_seg:
            end_ph = float(ph[-1])
            ax.barh(
                y_center,
                max(0.0, end_ph - start_ph),
                left=start_ph,
                height=height,
                color=color,
                alpha=0.85,
                edgecolor="#FFFFFF",
                linewidth=0.5,
                label=label if first_bar else None,
            )

    for leg_idx in range(4):
        y_base = 3 - leg_idx  # FL at top (3), RR at bottom (0)
        _draw_stance_bars(
            ax2_top, ph_t, st_t[:, leg_idx], y_base + 0.17, 0.28, "#1971C2",
            label="Trot Stance (β=0.50)" if leg_idx == 0 else None,
        )
        _draw_stance_bars(
            ax2_top, ph_c, st_c[:, leg_idx], y_base - 0.17, 0.28, "#E8590C",
            label="Crawl Stance (β_eff=0.83)" if leg_idx == 0 else None,
        )

    ax2_top.set_yticks([3, 2, 1, 0])
    ax2_top.set_yticklabels(["FL", "FR", "RL", "RR"], fontsize=8.5, fontweight="bold")
    ax2_top.set_xlim(0.0, 1.0)
    ax2_top.set_ylim(-0.55, 4.05)
    ax2_top.grid(True, axis="x", ls=":", alpha=0.55)
    ax2_top.legend(loc="upper center", fontsize=7.0, framealpha=0.95, ncol=2)
    ax2_top.set_title("2. 4-Leg Phase Diagram & Crawl CoM Margin", fontsize=10.3, fontweight="bold", pad=8)
    plt.setp(ax2_top.get_xticklabels(), visible=False)

    # Bottom sub-panel: Crawl static stability margin vs phase
    margin_mm = crawl_data["margins_sorted_m"] * 1e3
    min_m_mm = float(np.min(margin_mm))
    ax2_bot.plot(ph_c, margin_mm, color="#2B8A3E", lw=2.2, label=f"Crawl CoM Margin (min={min_m_mm:.1f} mm)")
    ax2_bot.fill_between(ph_c, 10.0, margin_mm, where=(margin_mm >= 10.0), color="#B2F2BB", alpha=0.45)
    ax2_bot.axhline(10.0, color="#E03131", ls="--", lw=1.6, label="Contract Gate (> 10.0 mm)")
    ax2_bot.set_xlabel("Normalized Gait Cycle Phase φ", fontsize=9.0, fontweight="bold")
    ax2_bot.set_ylabel("Margin (mm)", fontsize=8.8, fontweight="bold")
    ax2_bot.set_ylim(0.0, max(35.0, float(np.max(margin_mm)) * 1.15))
    ax2_bot.grid(True, ls=":", alpha=0.55)
    ax2_bot.legend(loc="lower right", fontsize=7.2, framealpha=0.95)

    # ------------------------------------------------------------------
    # Panel 3: FL Joint Angles & Angular Velocities over 1 Trot Cycle
    # ------------------------------------------------------------------
    gs_right = gridspec.GridSpecFromSubplotSpec(
        2, 1, subplot_spec=outer[0, 2], height_ratios=[1.0, 1.05], hspace=0.28
    )
    ax3_top = fig.add_subplot(gs_right[0, 0])
    ax3_bot = fig.add_subplot(gs_right[1, 0], sharex=ax3_top)

    t_s = trot_data["times"]
    q_fl_deg = np.degrees(trot_data["q_traj"][:, 0:3])
    dq_fl = trot_data["dq_dt"][:, 0:3]

    j_colors = ("#495057", "#1971C2", "#D9480F")
    j_labels = ("HAA (q1)", "HFE (q2)", "KFE (q3)")

    for j in range(3):
        ax3_top.plot(t_s, q_fl_deg[:, j], color=j_colors[j], lw=2.0, label=j_labels[j])
    ax3_top.set_ylabel("Angle (deg)", fontsize=8.8, fontweight="bold")
    ax3_top.grid(True, ls=":", alpha=0.55)
    ax3_top.legend(loc="right", fontsize=7.2, framealpha=0.95)
    ax3_top.set_title("3. FL Joint Angles & Rates (1 Trot Cycle)", fontsize=10.3, fontweight="bold", pad=8)
    plt.setp(ax3_top.get_xticklabels(), visible=False)

    for j in range(3):
        ax3_bot.plot(t_s, dq_fl[:, j], color=j_colors[j], lw=2.0, label=j_labels[j])
    ax3_bot.axhline(+vel_limit_rads, color="#E03131", ls="--", lw=1.6, label=f"STS3250 Limit (±{vel_limit_rads:.2f} rad/s)")
    ax3_bot.axhline(-vel_limit_rads, color="#E03131", ls="--", lw=1.6)
    ax3_bot.fill_between(t_s, -vel_limit_rads, +vel_limit_rads, color="#E7F5FF", alpha=0.35)
    ax3_bot.set_xlabel("Time over 1 Trot Cycle (s)", fontsize=9.0, fontweight="bold")
    ax3_bot.set_ylabel("Rate dq/dt (rad/s)", fontsize=8.8, fontweight="bold")
    ax3_bot.set_ylim(-vel_limit_rads * 1.22, +vel_limit_rads * 1.48)
    ax3_bot.grid(True, ls=":", alpha=0.55)
    ax3_bot.legend(loc="upper right", fontsize=6.9, framealpha=0.95, ncol=2)

    fig.suptitle(
        "Dingo-X Phase 7 — Offline Gait Trajectory, Support-Polygon Margin & STS3250 Velocity Envelope",
        fontsize=12.8,
        fontweight="bold",
        y=0.985,
    )
    fig.subplots_adjust(left=0.055, right=0.985, top=0.885, bottom=0.11)
    plt.savefig(plot_path)
    plt.close(fig)


def run_part1_offline_analysis(
    plot_path: Path,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Run offline gait + kinematics analysis and generate 3-panel plot."""
    kin = LegKinematics(RobotGeometry())
    fb = FourBarLinkage(FourBarParams())
    vel_limit = kin.geometry.velocity_limit
    results: List[CheckResult] = []

    trot_fwd = _simulate_steady_cycle(GaitMode.TROT, GaitCommand(vx=+0.16), kin, fb, dt=0.005)
    trot_turn = _simulate_steady_cycle(GaitMode.TROT, GaitCommand(wz=+0.55), kin, fb, dt=0.005)
    crawl_fwd = _simulate_steady_cycle(GaitMode.CRAWL, GaitCommand(vx=+0.06), kin, fb, dt=0.005)

    # 1. Reachability & 4-bar transmission angles across all modes
    all_reach = trot_fwd["all_reachable"] and trot_turn["all_reachable"] and crawl_fwd["all_reachable"]
    g_min = min(trot_fwd["gamma_min_deg"], trot_turn["gamma_min_deg"], crawl_fwd["gamma_min_deg"])
    g_max = max(trot_fwd["gamma_max_deg"], trot_turn["gamma_max_deg"], crawl_fwd["gamma_max_deg"])
    reach_ok = all_reach and (35.0 <= g_min) and (g_max <= 145.0)
    results.append(
        CheckResult(
            "offline_1_ik_reachability_and_4bar",
            "PASS" if reach_ok else "FAIL",
            f"all_reachable={all_reach}, gamma=[{g_min:.2f}, {g_max:.2f}] deg (bounds [35, 145])",
            {
                "all_reachable": all_reach,
                "gamma_min_deg": round(g_min, 3),
                "gamma_max_deg": round(g_max, 3),
            },
        )
    )

    # 2. Joint velocity envelope vs STS3250 limit (7.87 rad/s)
    max_dq_trot = trot_fwd["max_dq_dt"]
    max_dq_turn = trot_turn["max_dq_dt"]
    max_dq_crawl = crawl_fwd["max_dq_dt"]
    max_dq_all = max(max_dq_trot, max_dq_turn, max_dq_crawl)
    vel_ok = max_dq_all <= vel_limit
    results.append(
        CheckResult(
            "offline_2_sts3250_joint_velocities",
            "PASS" if vel_ok else "FAIL",
            f"max|dq/dt| = {max_dq_all:.3f} rad/s (trot_fwd={max_dq_trot:.3f}, "
            f"trot_turn={max_dq_turn:.3f}, crawl_fwd={max_dq_crawl:.3f} <= {vel_limit:.2f})",
            {
                "max_dq_trot_fwd_rads": round(max_dq_trot, 4),
                "max_dq_trot_turn_rads": round(max_dq_turn, 4),
                "max_dq_crawl_fwd_rads": round(max_dq_crawl, 4),
                "velocity_limit_rads": vel_limit,
            },
        )
    )

    # 3. Crawl 3-leg static stability margin (> 10 mm)
    min_crawl_margin_mm = crawl_fwd["min_margin_m"] * 1e3
    min_stance_legs = int(np.min(np.sum(crawl_fwd["in_stance"], axis=1)))
    crawl_ok = (min_stance_legs >= 3) and (min_crawl_margin_mm > 10.0)
    results.append(
        CheckResult(
            "offline_3_crawl_stability_margin",
            "PASS" if crawl_ok else "FAIL",
            f"min_stance_legs={min_stance_legs} (>=3), min_CoM_margin={min_crawl_margin_mm:.2f} mm (> 10.0 mm)",
            {
                "min_stance_legs": min_stance_legs,
                "min_com_margin_mm": round(min_crawl_margin_mm, 3),
                "max_com_margin_mm": round(float(np.max(crawl_fwd["margins_m"]) * 1e3), 3),
            },
        )
    )

    # 4. Smooth mode transitions (< 8 mm per 10 ms tick)
    gen_tr = GaitGenerator()
    dt_tr = 0.01
    seq = [
        (GaitMode.STAND, GaitCommand(), 0.25),
        (GaitMode.TROT, GaitCommand(vx=0.16), 0.70),
        (GaitMode.CRAWL, GaitCommand(vx=0.06), 1.00),
        (GaitMode.CROUCH, GaitCommand(), 0.50),
        (GaitMode.STAND, GaitCommand(), 0.50),
    ]
    pts: List[np.ndarray] = []
    for mode, cmd, dur in seq:
        gen_tr.set_mode(mode)
        for _ in range(int(round(dur / dt_tr))):
            pts.append(gen_tr.step(dt_tr, cmd).foot_positions_body.copy())
    max_step_mm = float(np.max(np.linalg.norm(np.diff(np.stack(pts, axis=0), axis=0), axis=2)) * 1e3)
    tr_ok = max_step_mm < 8.0
    results.append(
        CheckResult(
            "offline_4_smooth_mode_transitions",
            "PASS" if tr_ok else "FAIL",
            f"STAND->TROT->CRAWL->CROUCH->STAND max |dp| = {max_step_mm:.2f} mm (< 8.0 mm / 10 ms)",
            {"max_step_jump_mm": round(max_step_mm, 3)},
        )
    )

    generate_phase7_offline_plot(trot_fwd, crawl_fwd, plot_path, vel_limit_rads=vel_limit)

    part1_ok = all(r.status == "PASS" for r in results)
    extra = {
        "plot_path": str(plot_path),
        "trot_period_s": round(trot_fwd["period_s"], 4),
        "crawl_period_s": round(crawl_fwd["period_s"], 4),
    }
    return part1_ok, results, extra


# =============================================================================
# Part 2: Live Headless Gazebo Fortress 5-Scenario Locomotion Validation
# =============================================================================


def build_locomotion_validator_node_class():
    """Lazily import ROS 2 modules so `--offline-only` runs cleanly without ROS 2 sourced."""
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import FootTargets, GaitState
    from quadruped_interfaces.srv import SetGait
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from ros_gz_interfaces.msg import Contacts
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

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

    class Phase7LocomotionValidatorNode(Node):
        def __init__(self) -> None:
            super().__init__(
                "phase7_gait_locomotion_validator",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.latest_clock_sec: Optional[float] = None
            self.joint_states_ready: bool = False
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/joint_states": 0,
                "/odom/ground_truth": 0,
                "/quadruped/gait_state": 0,
                "/quadruped/foot_targets": 0,
                "/quadruped/gz_contacts": 0,
            }

            # Ground truth odom trace: (t_sim, x, y, z, roll, pitch, yaw_unwrapped)
            self.odom_history: List[Tuple[float, float, float, float, float, float, float]] = []
            self._last_raw_yaw: Optional[float] = None
            self._unwrapped_yaw: float = 0.0

            # Gazebo foot contact tracking: last sim time each leg had non-empty contact
            self._last_contact_sim_s: List[float] = [-1e9, -1e9, -1e9, -1e9]
            self.contact_history: List[Tuple[float, bool, bool, bool, bool]] = []

            self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
            self.create_subscription(JointState, "/joint_states", self._on_joint_states, sensor_data_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(GaitState, "/quadruped/gait_state", self._on_gait_state, state_pub_qos)
            self.create_subscription(FootTargets, "/quadruped/foot_targets", self._on_foot_targets, control_cmd_qos)

            for leg_idx, leg_name in enumerate(LEG_NAMES):
                self.create_subscription(
                    Contacts,
                    f"/quadruped/gz_contacts/{leg_name}",
                    lambda msg, idx=leg_idx: self._on_gz_contact(idx, msg),
                    sensor_data_qos,
                )

            self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", control_cmd_qos)
            self.set_gait_client = self.create_client(SetGait, "/quadruped/set_gait")

        def _on_clock(self, msg: Clock) -> None:
            self.latest_clock_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.rx_counts["/clock"] += 1

        def _on_joint_states(self, msg: JointState) -> None:
            self.rx_counts["/joint_states"] += 1
            if not self.joint_states_ready:
                names = set(msg.name)
                if all(j in names for j in CANONICAL_JOINTS):
                    self.joint_states_ready = True

        def _on_gait_state(self, _msg: GaitState) -> None:
            self.rx_counts["/quadruped/gait_state"] += 1

        def _on_foot_targets(self, _msg: FootTargets) -> None:
            self.rx_counts["/quadruped/foot_targets"] += 1

        def _on_gz_contact(self, leg_idx: int, msg: Contacts) -> None:
            self.rx_counts["/quadruped/gz_contacts"] += 1
            t_sim = self.latest_clock_sec
            if t_sim is None:
                return
            if len(msg.contacts) > 0:
                self._last_contact_sim_s[leg_idx] = t_sim

        def current_contacts(self, t_sim: float) -> Tuple[bool, bool, bool, bool]:
            return tuple(
                (t_sim - self._last_contact_sim_s[i]) <= CONTACT_HOLD_SIM_S
                for i in range(4)
            )  # type: ignore[return-value]

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            t_sim = self.latest_clock_sec
            if t_sim is None:
                st = msg.header.stamp
                t_sim = float(st.sec) + float(st.nanosec) * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            roll, pitch, yaw_raw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))

            if self._last_raw_yaw is None:
                self._unwrapped_yaw = yaw_raw
            else:
                dyaw = yaw_raw - self._last_raw_yaw
                while dyaw > math.pi:
                    dyaw -= 2.0 * math.pi
                while dyaw < -math.pi:
                    dyaw += 2.0 * math.pi
                self._unwrapped_yaw += dyaw
            self._last_raw_yaw = yaw_raw

            self.odom_history.append(
                (t_sim, float(p.x), float(p.y), float(p.z), roll, pitch, self._unwrapped_yaw)
            )
            c0, c1, c2, c3 = self.current_contacts(t_sim)
            self.contact_history.append((t_sim, c0, c1, c2, c3))

        def ready(self) -> bool:
            return (
                self.latest_clock_sec is not None
                and self.joint_states_ready
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/quadruped/gait_state"] > 0
                and self.rx_counts["/quadruped/foot_targets"] > 0
                and self.set_gait_client.service_is_ready()
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            if not self.joint_states_ready:
                out.append("/joint_states (all 12 canonical)")
            if self.rx_counts["/odom/ground_truth"] <= 0:
                out.append("/odom/ground_truth")
            if self.rx_counts["/quadruped/gait_state"] <= 0:
                out.append("/quadruped/gait_state")
            if self.rx_counts["/quadruped/foot_targets"] <= 0:
                out.append("/quadruped/foot_targets")
            if not self.set_gait_client.service_is_ready():
                out.append("/quadruped/set_gait service")
            return out

        def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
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

    return Phase7LocomotionValidatorNode


def generate_phase7_gazebo_plot(
    odom_history: Sequence[Tuple[float, float, float, float, float, float, float]],
    contact_history: Sequence[Tuple[float, bool, bool, bool, bool]],
    stage_windows: Sequence[Dict[str, Any]],
    plot_path: Path,
) -> None:
    """Generate crisp 3-panel live Gazebo Fortress 5-scenario locomotion figure."""
    if not odom_history or not stage_windows:
        return

    plot_path.parent.mkdir(parents=True, exist_ok=True)
    t_zero = float(stage_windows[0]["t_start_sim"])
    t_end = float(stage_windows[-1]["t_end_sim"])

    od = np.array([s for s in odom_history if t_zero - 0.5 <= s[0] <= t_end + 0.5], dtype=float)
    ct = [s for s in contact_history if t_zero - 0.5 <= s[0] <= t_end + 0.5]
    if od.shape[0] < 2:
        return

    t_od = od[:, 0] - t_zero
    x_od = od[:, 1]
    y_od = od[:, 2]
    z_od = od[:, 3]
    roll_deg = np.degrees(od[:, 4])
    pitch_deg = np.degrees(od[:, 5])
    yaw_deg = np.degrees(od[:, 6])

    fig = plt.figure(figsize=(18.8, 6.2), dpi=170)
    fig.patch.set_facecolor("#FFFFFF")
    outer = gridspec.GridSpec(1, 3, figure=fig, width_ratios=[1.1, 1.1, 1.15], wspace=0.28)

    stage_colors = ("#E7F5FF", "#FFF4E6", "#F3F0FF", "#EBFBEE", "#FFF9DB")

    def _shade_stages(ax, add_labels: bool = False) -> None:
        for idx, win in enumerate(stage_windows):
            t0 = float(win["t_start_sim"]) - t_zero
            t1 = float(win["t_end_sim"]) - t_zero
            ax.axvspan(t0, t1, color=stage_colors[idx % len(stage_colors)], alpha=0.55, zorder=0)
            ax.axvline(t0, color="#ADB5BD", ls=":", lw=0.9, zorder=1)
            if add_labels:
                ax.text(
                    0.5 * (t0 + t1),
                    0.965,
                    win["short_label"],
                    transform=ax.get_xaxis_transform(),
                    ha="center",
                    va="top",
                    fontsize=6.8,
                    fontweight="bold",
                    color="#343A40",
                    bbox=dict(boxstyle="round,pad=0.18", fc="#FFFFFF", ec="#CED4DA", alpha=0.85),
                )

    # ------------------------------------------------------------------
    # Panel 1: World X/Y & Unwrapped Yaw Across the 5 Stages
    # ------------------------------------------------------------------
    ax1 = fig.add_subplot(outer[0, 0])
    _shade_stages(ax1, add_labels=True)
    l1, = ax1.plot(t_od, x_od, color="#1971C2", lw=2.2, label="World X (m)")
    l2, = ax1.plot(t_od, y_od, color="#2B8A3E", lw=2.0, ls="--", label="World Y (m)")
    ax1.set_xlabel("Elapsed Sim Time (s)", fontsize=9.0, fontweight="bold")
    ax1.set_ylabel("World Position X, Y (m)", fontsize=9.0, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.55)

    ax1_r = ax1.twinx()
    l3, = ax1_r.plot(t_od, yaw_deg, color="#D9480F", lw=2.0, ls="-.", label="Unwrapped Yaw (deg)")
    ax1_r.set_ylabel("Yaw Angle (deg)", fontsize=9.0, fontweight="bold", color="#D9480F")
    ax1_r.tick_params(axis="y", colors="#D9480F")
    ax1.legend(handles=[l1, l2, l3], loc="lower left", fontsize=7.4, framealpha=0.95)
    ax1.set_xlim(max(0.0, float(t_od[0])), float(t_od[-1]))
    ax1.set_title("1. World X / Y Trajectory & Yaw Across 5 Stages", fontsize=10.3, fontweight="bold", pad=8)

    # ------------------------------------------------------------------
    # Panel 2: Torso Height z(t) & Roll/Pitch Attitude
    # ------------------------------------------------------------------
    gs_mid = gridspec.GridSpecFromSubplotSpec(
        2, 1, subplot_spec=outer[0, 1], height_ratios=[0.95, 1.05], hspace=0.22
    )
    ax2_top = fig.add_subplot(gs_mid[0, 0])
    ax2_bot = fig.add_subplot(gs_mid[1, 0], sharex=ax2_top)

    _shade_stages(ax2_top, add_labels=True)
    ax2_top.plot(t_od, z_od, color="#1864AB", lw=2.0, label="Base Height z(t)")
    ax2_top.axhline(0.215, color="#2B8A3E", ls="--", lw=1.2, label="H_nom = 0.215 m")
    ax2_top.axhline(0.150, color="#E03131", ls=":", lw=1.4, label="Trot Min z = 0.15 m")
    ax2_top.set_ylabel("Height z (m)", fontsize=8.8, fontweight="bold")
    ax2_top.set_ylim(0.12, 0.255)
    ax2_top.grid(True, ls=":", alpha=0.55)
    ax2_top.legend(loc="lower left", fontsize=6.9, framealpha=0.95, ncol=3)
    ax2_top.set_title("2. Torso Height & Roll/Pitch Stability", fontsize=10.3, fontweight="bold", pad=8)
    plt.setp(ax2_top.get_xticklabels(), visible=False)

    _shade_stages(ax2_bot, add_labels=False)
    ax2_bot.plot(t_od, roll_deg, color="#1971C2", lw=1.7, label="Roll (deg)")
    ax2_bot.plot(t_od, pitch_deg, color="#D9480F", lw=1.7, label="Pitch (deg)")
    ax2_bot.axhline(+15.0, color="#E03131", ls="--", lw=1.2, label="±15° Trot Gate")
    ax2_bot.axhline(-15.0, color="#E03131", ls="--", lw=1.2)
    ax2_bot.axhline(+10.0, color="#F08C00", ls=":", lw=1.1, label="±10° Crawl Gate")
    ax2_bot.axhline(-10.0, color="#F08C00", ls=":", lw=1.1)
    ax2_bot.set_xlabel("Elapsed Sim Time (s)", fontsize=9.0, fontweight="bold")
    ax2_bot.set_ylabel("Attitude (deg)", fontsize=8.8, fontweight="bold")
    ax2_bot.set_ylim(-19.0, 19.0)
    ax2_bot.set_xlim(max(0.0, float(t_od[0])), float(t_od[-1]))
    ax2_bot.grid(True, ls=":", alpha=0.55)
    ax2_bot.legend(loc="lower left", fontsize=6.9, framealpha=0.95, ncol=2)

    # ------------------------------------------------------------------
    # Panel 3: 4-Foot Gazebo Contact Duty Pattern (Trot vs Crawl Zoom)
    # ------------------------------------------------------------------
    gs_right = gridspec.GridSpecFromSubplotSpec(
        2, 1, subplot_spec=outer[0, 2], height_ratios=[1.0, 1.0], hspace=0.34
    )
    ax3_top = fig.add_subplot(gs_right[0, 0])
    ax3_bot = fig.add_subplot(gs_right[1, 0])

    def _plot_contact_window(ax, t_win_start: float, t_win_end: float, bar_color: str, title_str: str) -> None:
        sub = [s for s in ct if t_win_start <= s[0] <= t_win_end]
        if len(sub) < 2:
            ax.text(0.5, 0.5, "No Gazebo contact samples", ha="center", va="center", transform=ax.transAxes)
            return
        t_sub = np.array([s[0] - t_win_start for s in sub], dtype=float)
        c_mat = np.array([[s[1], s[2], s[3], s[4]] for s in sub], dtype=bool)
        for leg_idx in range(4):
            y_pos = 3 - leg_idx
            in_seg = False
            seg_t0 = 0.0
            for k in range(len(t_sub)):
                if c_mat[k, leg_idx] and not in_seg:
                    in_seg = True
                    seg_t0 = float(t_sub[k])
                elif (not c_mat[k, leg_idx]) and in_seg:
                    in_seg = False
                    ax.barh(y_pos, max(0.0, float(t_sub[k]) - seg_t0), left=seg_t0, height=0.55, color=bar_color, alpha=0.88)
            if in_seg:
                ax.barh(y_pos, max(0.0, float(t_sub[-1]) - seg_t0), left=seg_t0, height=0.55, color=bar_color, alpha=0.88)
        ax.set_yticks([3, 2, 1, 0])
        ax.set_yticklabels(["FL", "FR", "RL", "RR"], fontsize=8.3, fontweight="bold")
        ax.set_xlim(0.0, max(0.1, t_win_end - t_win_start))
        ax.set_ylim(-0.5, 3.55)
        ax.grid(True, axis="x", ls=":", alpha=0.55)
        ax.set_title(title_str, fontsize=9.3, fontweight="bold", pad=5)

    # Top: 2.5 s zoom of Trot Forward (diagonal pair cycling)
    w_trot = stage_windows[0]
    trot_z0 = float(w_trot["t_start_sim"]) + 1.0
    trot_z1 = min(float(w_trot["t_end_sim"]), trot_z0 + 2.5)
    _plot_contact_window(ax3_top, trot_z0, trot_z1, "#1971C2", "3a. Gazebo Foot Contacts: Trot Fwd (2.5 s Zoom)")
    ax3_top.set_xlabel("Window Time (s)", fontsize=8.2)

    # Bottom: 4.5 s zoom of Crawl Forward (3-leg sequential support)
    w_crawl = stage_windows[-1]
    crawl_z0 = float(w_crawl["t_start_sim"]) + 0.8
    crawl_z1 = min(float(w_crawl["t_end_sim"]), crawl_z0 + 4.5)
    _plot_contact_window(ax3_bot, crawl_z0, crawl_z1, "#E8590C", "3b. Gazebo Foot Contacts: Crawl Fwd (4.5 s Zoom)")
    ax3_bot.set_xlabel("Window Time (s)", fontsize=8.5, fontweight="bold")

    fig.suptitle(
        "Dingo-X Phase 7 — Live Headless Gazebo Fortress 5-Scenario Locomotion Validation",
        fontsize=12.8,
        fontweight="bold",
        y=0.985,
    )
    fig.subplots_adjust(left=0.055, right=0.985, top=0.885, bottom=0.11)
    plt.savefig(plot_path)
    plt.close(fig)


def run_part2_live_gazebo_locomotion(
    workspace: Path,
    plot_path: Path,
    wait_timeout_s: float = 45.0,
    stage_wall_timeout_s: float = 120.0,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Launch headless Gazebo Fortress via sim.launch.py and run 5-scenario locomotion checks."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    results: List[CheckResult] = []
    diag: Dict[str, Any] = {}
    session_tag = uuid.uuid4().hex[:12]

    sim_cmd = [
        "ros2",
        "launch",
        "quadruped_bringup",
        "sim.launch.py",
        "world:=flat",
        "headless:=true",
    ]
    diag["sim_launch_cmd"] = sim_cmd

    env = os.environ.copy()
    env[SESSION_ENV_KEY] = session_tag

    sim_proc: Optional[subprocess.Popen] = None
    sim_pgid: Optional[int] = None
    sim_logs: Deque[str] = collections.deque(maxlen=200)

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
        print(f"[Part 2] Launching Gazebo + Control Stack: {' '.join(sim_cmd)}")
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

        NodeCls = build_locomotion_validator_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        node = NodeCls()
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        # Wait for simulation & gait stack to come online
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
                    "gazebo_startup_topics",
                    "FAIL",
                    f"Timed out after {wait_timeout_s:.1f}s waiting for: {missing}",
                    {"missing": missing, "rx_counts": dict(node.rx_counts)},
                )
            )
            diag["sim_log_tail"] = list(sim_logs)[-50:]
            return False, results, diag

        print(
            f"[Part 2] Stack live in {time.monotonic() - t_wait0:.1f}s "
            f"(sim_t={node.latest_clock_sec:.2f}s). Settling 1.0 s in STAND..."
        )

        # Helper: spin for `dur_sim` seconds while publishing /cmd_vel at 20 Hz
        def _spin_publish(vx: float, vy: float, wz: float, dur_sim: float, label: str) -> Tuple[float, float]:
            t_sim0 = float(node.latest_clock_sec)
            t_sim_end = t_sim0 + dur_sim
            t_wall0 = time.monotonic()
            last_pub_wall = 0.0
            while True:
                if sim_proc.poll() is not None:
                    raise RuntimeError(f"sim.launch.py exited during {label} (rc={sim_proc.returncode})")
                executor.spin_once(timeout_sec=0.015)
                now_wall = time.monotonic()
                now_sim = float(node.latest_clock_sec)
                if (now_wall - t_wall0) > stage_wall_timeout_s:
                    raise TimeoutError(
                        f"Wall timeout ({stage_wall_timeout_s:.1f}s) during {label} "
                        f"(sim {now_sim - t_sim0:.2f}/{dur_sim:.2f}s)"
                    )
                # Publish /cmd_vel at 20 Hz (every 50 ms wall) so dead-man timeout never fires
                if (now_wall - last_pub_wall) >= 0.05:
                    node.publish_cmd_vel(vx, vy, wz)
                    last_pub_wall = now_wall
                if now_sim >= t_sim_end:
                    break
            return t_sim0, float(node.latest_clock_sec)

        # Initial 1.0 s settle in STAND
        _spin_publish(0.0, 0.0, 0.0, 1.0, "initial_stand_settle")

        scenario_summaries: List[Dict[str, Any]] = []
        stage_windows: List[Dict[str, Any]] = []

        for sc in SCENARIOS:
            ok_srv, msg_srv = node.call_set_gait(executor, mode=sc.mode)
            if not ok_srv:
                results.append(
                    CheckResult(sc.scenario_id, "FAIL", f"SetGait(mode={sc.mode}) failed: {msg_srv}")
                )
                continue

            # Brief 0.25 s transition lead-in at commanded velocity? No: start measuring right at command
            t_sim0, t_sim1 = _spin_publish(sc.vx, sc.vy, sc.wz, sc.duration_sim_s, sc.scenario_id)

            stage_windows.append(
                {
                    "scenario_id": sc.scenario_id,
                    "short_label": sc.short_label,
                    "t_start_sim": t_sim0,
                    "t_end_sim": t_sim1,
                }
            )

            # Extract scenario odom and contact samples
            od_seg = [s for s in node.odom_history if t_sim0 <= s[0] <= t_sim1]
            ct_seg = [s for s in node.contact_history if t_sim0 <= s[0] <= t_sim1]
            if len(od_seg) < 10:
                results.append(
                    CheckResult(sc.scenario_id, "FAIL", f"Insufficient odom samples ({len(od_seg)})")
                )
                continue

            x0, y0, yaw0 = od_seg[0][1], od_seg[0][2], od_seg[0][6]
            x1, y1, yaw1 = od_seg[-1][1], od_seg[-1][2], od_seg[-1][6]

            world_dx = x1 - x0
            world_dy = y1 - y0
            # Heading-aligned forward/lateral displacement from start orientation yaw0
            fwd_dx = world_dx * math.cos(yaw0) + world_dy * math.sin(yaw0)
            lat_dy = -world_dx * math.sin(yaw0) + world_dy * math.cos(yaw0)
            dyaw_rad = yaw1 - yaw0

            z_vals = np.array([s[3] for s in od_seg], dtype=float)
            roll_deg_vals = np.degrees(np.array([s[4] for s in od_seg], dtype=float))
            pitch_deg_vals = np.degrees(np.array([s[5] for s in od_seg], dtype=float))

            min_z = float(np.min(z_vals))
            mean_z = float(np.mean(z_vals))
            max_abs_roll = float(np.max(np.abs(roll_deg_vals)))
            max_abs_pitch = float(np.max(np.abs(pitch_deg_vals)))

            upright_ok = (
                max_abs_roll < sc.max_roll_deg
                and max_abs_pitch < sc.max_pitch_deg
                and min_z > sc.min_z_m
            )

            # Contact cycling metrics
            contact_transitions = [0, 0, 0, 0]
            contact_duty = [0.0, 0.0, 0.0, 0.0]
            if len(ct_seg) >= 2:
                c_arr = np.array([[s[1], s[2], s[3], s[4]] for s in ct_seg], dtype=bool)
                for leg_i in range(4):
                    contact_duty[leg_i] = float(np.mean(c_arr[:, leg_i]))
                    contact_transitions[leg_i] = int(np.sum(np.diff(c_arr[:, leg_i].astype(int)) != 0))

            # Scenario-specific acceptance criteria
            if sc.scenario_id == "scenario_1_trot_forward":
                motion_ok = fwd_dx > 0.35
                gate_desc = f"fwd_dx={fwd_dx:+.3f} m (> +0.35)"
            elif sc.scenario_id == "scenario_2_trot_backward":
                motion_ok = fwd_dx < -0.20
                gate_desc = f"fwd_dx={fwd_dx:+.3f} m (< -0.20)"
            elif sc.scenario_id == "scenario_3_trot_turn":
                motion_ok = dyaw_rad > 0.60
                gate_desc = f"dyaw={dyaw_rad:+.3f} rad ({math.degrees(dyaw_rad):+.1f} deg > +34.4 deg)"
            elif sc.scenario_id == "scenario_4_trot_inplace":
                # Rhythmic diagonal contact cycling & bounded drift
                has_cycling = min(contact_transitions) >= 2
                low_drift = abs(fwd_dx) < 0.15 and abs(lat_dy) < 0.15
                motion_ok = has_cycling and low_drift
                gate_desc = (
                    f"drift=({fwd_dx:+.3f}, {lat_dy:+.3f}) m (<0.15), "
                    f"contact_transitions={contact_transitions}"
                )
            elif sc.scenario_id == "scenario_5_crawl_forward":
                motion_ok = fwd_dx > 0.12
                gate_desc = f"fwd_dx={fwd_dx:+.3f} m (> +0.12)"
            else:
                motion_ok = True
                gate_desc = ""

            sc_ok = upright_ok and motion_ok
            detail = (
                f"{sc.label}: {gate_desc}, "
                f"max|r|={max_abs_roll:.2f} deg (<{sc.max_roll_deg:.0f}), "
                f"max|p|={max_abs_pitch:.2f} deg (<{sc.max_pitch_deg:.0f}), "
                f"min_z={min_z:.4f} m (>{sc.min_z_m:.2f})"
            )
            sc_data = {
                "label": sc.label,
                "mode": sc.mode,
                "cmd": {"vx": sc.vx, "vy": sc.vy, "wz": sc.wz},
                "duration_sim_s": round(t_sim1 - t_sim0, 3),
                "world_dx_m": round(world_dx, 4),
                "world_dy_m": round(world_dy, 4),
                "body_fwd_dx_m": round(fwd_dx, 4),
                "body_lat_dy_m": round(lat_dy, 4),
                "dyaw_rad": round(dyaw_rad, 4),
                "dyaw_deg": round(math.degrees(dyaw_rad), 2),
                "min_z_m": round(min_z, 4),
                "mean_z_m": round(mean_z, 4),
                "max_abs_roll_deg": round(max_abs_roll, 3),
                "max_abs_pitch_deg": round(max_abs_pitch, 3),
                "contact_duty": [round(v, 3) for v in contact_duty],
                "contact_transitions": contact_transitions,
                "sample_count": len(od_seg),
            }
            scenario_summaries.append(sc_data)
            results.append(CheckResult(sc.scenario_id, "PASS" if sc_ok else "FAIL", detail, sc_data))
            print(f"  [{'PASS' if sc_ok else 'FAIL'}] {detail}")

            # Brief 0.6 s settle in STAND between scenarios so next stage begins cleanly
            node.call_set_gait(executor, mode=int(GaitMode.STAND))
            _spin_publish(0.0, 0.0, 0.0, 0.6, f"{sc.scenario_id}_post_stand")

        diag["scenarios"] = scenario_summaries
        diag["rx_counts"] = dict(node.rx_counts)

        # Generate 3-panel live Gazebo locomotion figure
        generate_phase7_gazebo_plot(node.odom_history, node.contact_history, stage_windows, plot_path)
        diag["plot_path"] = str(plot_path)
        print(f"  Saved live Gazebo 3-panel locomotion plot: {plot_path}")

        part2_ok = len(results) == len(SCENARIOS) and all(r.status == "PASS" for r in results)
        if not part2_ok:
            diag["sim_log_tail"] = list(sim_logs)[-50:]
        return part2_ok, results, diag

    except Exception as exc:
        results.append(CheckResult("gazebo_locomotion_exception", "FAIL", str(exc)))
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
            f"[Part 2] Cleanup complete (pgids={cleanup['pgids']}, sigterm={cleanup['sigterm_sent']}, "
            f"sigkill={cleanup['sigkill_sent']}, lingering={cleanup['lingering_pids_after_kill']})"
        )


# =============================================================================
# CLI Entrypoint
# =============================================================================


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Phase 7 Offline Gait/Kinematics Analysis & Live Gazebo Locomotion Validator"
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=DEFAULT_WORKSPACE,
        help="Path to adaptive_quadruped_ws",
    )
    parser.add_argument(
        "--offline-plot-path",
        type=Path,
        default=None,
        help="Output offline 3-panel PNG (default: <ws>/docs/validation/phase7_gait_trajectories.png)",
    )
    parser.add_argument(
        "--gazebo-plot-path",
        type=Path,
        default=None,
        help="Output Gazebo 3-panel PNG (default: <ws>/docs/validation/phase7_gazebo_locomotion.png)",
    )
    parser.add_argument(
        "--report-path",
        type=Path,
        default=None,
        help="Output JSON report path (default: <ws>/docs/validation/phase7_gait_report.json)",
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--with-gazebo",
        dest="with_gazebo",
        action="store_true",
        default=True,
        help="Run Part 2 live headless Gazebo Fortress 5-scenario locomotion validation (default).",
    )
    mode_group.add_argument(
        "--offline-only",
        dest="with_gazebo",
        action="store_false",
        help="Run Part 1 offline gait & kinematics checks + plot only (skip Gazebo).",
    )
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=45.0,
        help="Max wall-clock seconds to wait for sim.launch.py stack topics/services (default: 45.0).",
    )
    parser.add_argument(
        "--stage-wall-timeout",
        type=float,
        default=120.0,
        help="Max wall-clock seconds per Gazebo locomotion scenario (default: 120.0).",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    workspace = args.workspace.resolve()
    val_dir = workspace / "docs" / "validation"
    offline_plot = (
        args.offline_plot_path
        if args.offline_plot_path is not None
        else val_dir / "phase7_gait_trajectories.png"
    )
    gazebo_plot = (
        args.gazebo_plot_path
        if args.gazebo_plot_path is not None
        else val_dir / "phase7_gazebo_locomotion.png"
    )
    report_path = (
        args.report_path
        if args.report_path is not None
        else val_dir / "phase7_gait_report.json"
    )

    print("=" * 80)
    print("Dingo-X Phase 7 Gait Generation & Live Gazebo Locomotion Verification Suite")
    print(f"Workspace    : {workspace}")
    print(f"Offline Plot : {offline_plot}")
    print(f"Gazebo Plot  : {gazebo_plot}")
    print(f"Report       : {report_path}")
    print(f"Mode         : {'Offline + Live Gazebo' if args.with_gazebo else 'Offline Only'}")
    print("=" * 80)

    print("\n--- Part 1: Offline Gait Trajectories, CoM Stability & Kinematics Envelope ---")
    part1_ok, p1_results, p1_extra = run_part1_offline_analysis(plot_path=offline_plot)
    for r in p1_results:
        print(f"  [{r.status:4s}] {r.name:34s} : {r.detail}")
    print(f"  Saved offline 3-panel plot: {offline_plot}")

    report: Dict[str, Any] = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "workspace": str(workspace),
        "overall_status": "FAIL",
        "part_1_offline_gait_analysis": {
            "status": "PASS" if part1_ok else "FAIL",
            "checks": [r.to_dict() for r in p1_results],
            "plot_path": str(offline_plot),
            "details": p1_extra,
        },
        "part_2_live_gazebo_locomotion": {
            "status": "SKIP",
            "checks": [],
            "plot_path": str(gazebo_plot),
            "diagnostics": {},
        },
    }

    part2_ok = True
    if args.with_gazebo:
        print("\n--- Part 2: Live Headless Gazebo Fortress 5-Scenario Locomotion ---")
        part2_ok, p2_results, p2_diag = run_part2_live_gazebo_locomotion(
            workspace=workspace,
            plot_path=gazebo_plot,
            wait_timeout_s=args.wait_timeout,
            stage_wall_timeout_s=args.stage_wall_timeout,
        )
        report["part_2_live_gazebo_locomotion"] = {
            "status": "PASS" if part2_ok else "FAIL",
            "checks": [r.to_dict() for r in p2_results],
            "plot_path": str(gazebo_plot),
            "diagnostics": p2_diag,
        }

    overall_ok = part1_ok and part2_ok
    report["overall_status"] = "PASS" if overall_ok else "FAIL"

    report_path.parent.mkdir(parents=True, exist_ok=True)
    with report_path.open("w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)

    print("\n" + "=" * 80)
    print(f"PHASE 7 VALIDATION OVERALL STATUS: {report['overall_status']}")
    print(f"Report written to: {report_path}")
    print("=" * 80)
    return 0 if overall_ok else 1


if __name__ == "__main__":
    sys.exit(main())
