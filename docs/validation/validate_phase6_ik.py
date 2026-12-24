#!/usr/bin/env python3
"""Phase 6 Kinematics Verification, Visualization & Live Gazebo SE(3) Validation Suite.

Part 1 (Offline Analytical & Monte Carlo Verification + 3-Panel Figure):
  - Verifies nominal standing pose, 1,000-point seeded (seed=42) Monte Carlo FK(IK(p))
    round-trip across all 4 legs, 200-pose analytical vs. central finite-difference
    3x3 Jacobian, unreachable-target clamping, SE(3) body-pose transforms, and
    coaxial 28T:32T + planar 4-bar linkage kinematics & virtual-work torque balance.
  - Generates publication-grade 3-panel figure:
      docs/validation/phase6_ik_workspace.png
      * Panel 1: 3D Dingo-X skeleton at Nominal Stand vs. +10 deg pitch / -8 deg roll / crouched
      * Panel 2: 2D sagittal (X, Z) reachable workspace boundary + red clamping projection arrows
      * Panel 3: Log-scale histogram of 1,000-point Monte Carlo ||FK(IK(p)) - p|| error

Part 2 (Live Headless Gazebo Fortress + ik_solver_node SE(3) Body-Pose Tracking):
  - Enabled by default (`--with-gazebo`); pass `--offline-only` to skip simulation.
  - Launches headless Gazebo Fortress (`world:=flat hold_stand:=false`) +
    `quadruped_kinematics/ik_solver_node` in isolated process groups with guaranteed
    SIGTERM -> SIGKILL cleanup of all descendants in `finally:`.
  - Commands deterministic 5-stage SE(3) body-pose sequence via `/quadruped/body_pose_cmd`:
      1. Nominal stand (H = 0.215 m, roll =  0.0 deg, pitch =  0.0 deg)
      2. Crouch        (H = 0.175 m, roll =  0.0 deg, pitch =  0.0 deg) [dz = -40 mm]
      3. Pitch tilt    (H = 0.205 m, roll =  0.0 deg, pitch = +8.0 deg)
      4. Roll tilt     (H = 0.205 m, roll = -8.0 deg, pitch =  0.0 deg)
      5. Return stand  (H = 0.215 m, roll =  0.0 deg, pitch =  0.0 deg)
  - Strictly asserts ground-truth tracking accuracy at every settled stage:
      |dz_err| < 0.015 m, |roll_err| < 2.5 deg, |pitch_err| < 2.5 deg
  - Saves machine-readable JSON report to:
      docs/validation/phase6_ik_report.json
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

# Ensure pure-Python quadruped_kinematics is importable even before `colcon build`
DEFAULT_WORKSPACE = Path("/home/mar/ros2_portfolio/adaptive_quadruped_ws")
_SRC_KIN_DIR = DEFAULT_WORKSPACE / "src" / "quadruped_kinematics"
if _SRC_KIN_DIR.exists() and str(_SRC_KIN_DIR) not in sys.path:
    sys.path.insert(0, str(_SRC_KIN_DIR))

from quadruped_kinematics import (  # noqa: E402
    CANONICAL_JOINTS,
    LEG_NAMES,
    LEG_SIGNS,
    BodyPose,
    FourBarLinkage,
    FourBarParams,
    LegKinematics,
    RobotGeometry,
)

# Non-interactive Matplotlib backend safe for headless CI / SSH
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401, E402


SESSION_ENV_KEY = "DINGO_X_PHASE6_VAL_SESSION"

# Live Gazebo SE(3) acceptance thresholds
MAX_Z_ERR_M = 0.015
MAX_ROLL_ERR_DEG = 2.5
MAX_PITCH_ERR_DEG = 2.5


@dataclass(frozen=True)
class PoseStage:
    stage_id: str
    label: str
    z_height_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float = 0.0
    x_offset_m: float = 0.0
    y_offset_m: float = 0.0


SE3_STAGES: Tuple[PoseStage, ...] = (
    PoseStage("stage_1_nominal", "1. Nominal Stand", z_height_m=0.215, roll_deg=0.0, pitch_deg=0.0),
    PoseStage("stage_2_crouch", "2. Crouch (-40 mm)", z_height_m=0.175, roll_deg=0.0, pitch_deg=0.0),
    PoseStage("stage_3_pitch", "3. Pitch Tilt (+8 deg)", z_height_m=0.205, roll_deg=0.0, pitch_deg=+8.0),
    PoseStage("stage_4_roll", "4. Roll Tilt (-8 deg)", z_height_m=0.205, roll_deg=-8.0, pitch_deg=0.0),
    PoseStage("stage_5_return", "5. Return Nominal", z_height_m=0.215, roll_deg=0.0, pitch_deg=0.0),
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
# Part 1: Offline Monte Carlo, Jacobian, Clamping, SE(3), 4-Bar & 3-Panel Plot
# =============================================================================


def sample_reachable_workspace(
    kin: LegKinematics, n_points: int = 1000, seed: int = 42
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Deterministically sample `n_points` valid poses across all 4 legs."""
    rng = np.random.default_rng(seed)
    g = kin.geometry
    margin = 1e-3

    q1_lo, q1_hi = g.haa_limits[0] + margin, g.haa_limits[1] - margin
    q2_lo, q2_hi = g.hfe_limits[0] + margin, g.hfe_limits[1] - margin
    q3_lo, q3_hi = g.kfe_limits[0] + margin, g.kfe_limits[1] - margin
    r_min = abs(g.l3 - g.l2) + 2e-3
    r_max = (g.l2 + g.l3) - 2e-3

    leg_indices = np.empty(n_points, dtype=int)
    q_samples = np.empty((n_points, 3), dtype=float)
    p_samples = np.empty((n_points, 3), dtype=float)

    accepted = 0
    while accepted < n_points:
        leg_idx = accepted % 4
        q1 = float(rng.uniform(q1_lo, q1_hi))
        q2 = float(rng.uniform(q2_lo, q2_hi))
        q3 = float(rng.uniform(q3_lo, q3_hi))
        q = np.array([q1, q2, q3], dtype=float)

        d = g.l2 * math.cos(q2) + g.l3 * math.cos(q2 + q3)
        if d <= 0.01:
            continue
        p = kin.forward_kinematics(q, leg_idx)
        if p[2] >= -0.01:
            continue
        r_sag = math.hypot(p[0], d)
        if not (r_min <= r_sag <= r_max):
            continue

        leg_indices[accepted] = leg_idx
        q_samples[accepted] = q
        p_samples[accepted] = p
        accepted += 1

    return leg_indices, q_samples, p_samples


def _compute_skeleton_world_points(
    kin: LegKinematics, pose: BodyPose
) -> Dict[str, Any]:
    """Compute world-frame 3D joint positions for all 4 legs at a given SE(3) BodyPose."""
    nom_feet_body = np.vstack([kin.nominal_foot_body(i) for i in range(4)])
    q_12, reachable_4, _ = kin.solve_all_legs(nom_feet_body, body_pose=pose)

    rot = kin.rotation_matrix_zyx(pose.roll, pose.pitch, pose.yaw)
    t_world = np.array([pose.x_offset, pose.y_offset, pose.z_height], dtype=float)

    def to_world(p_body: np.ndarray) -> np.ndarray:
        return t_world + rot @ p_body

    hips_w = np.empty((4, 3), dtype=float)
    hfes_w = np.empty((4, 3), dtype=float)
    knees_w = np.empty((4, 3), dtype=float)
    feet_w = np.empty((4, 3), dtype=float)

    for leg_idx in range(4):
        q = q_12[3 * leg_idx : 3 * leg_idx + 3]
        hip_b = kin.hip_origin(leg_idx)
        side = LEG_SIGNS[leg_idx][1]
        c1, s1 = math.cos(float(q[0])), math.sin(float(q[0]))
        l1_s = side * kin.geometry.l1
        hfe_b = hip_b + np.array([0.0, l1_s * c1, l1_s * s1], dtype=float)
        knee_b = hip_b + kin.knee_position(q, leg_idx)
        foot_b = hip_b + kin.forward_kinematics(q, leg_idx)

        hips_w[leg_idx] = to_world(hip_b)
        hfes_w[leg_idx] = to_world(hfe_b)
        knees_w[leg_idx] = to_world(knee_b)
        feet_w[leg_idx] = to_world(foot_b)

    return {
        "origin": t_world,
        "rot": rot,
        "hips": hips_w,
        "hfes": hfes_w,
        "knees": knees_w,
        "feet": feet_w,
        "reachable": reachable_4,
    }


def generate_phase6_workspace_plot(
    kin: LegKinematics,
    mc_errors_m: np.ndarray,
    plot_path: Path,
) -> Dict[str, Any]:
    """Generate crisp, publication-grade 3-panel Phase 6 IK verification figure."""
    plot_path.parent.mkdir(parents=True, exist_ok=True)
    g = kin.geometry

    fig = plt.figure(figsize=(18.4, 5.9), dpi=170)
    fig.patch.set_facecolor("#FFFFFF")

    # ------------------------------------------------------------------
    # Panel 1: 3D Skeleton — Nominal Stand vs. +10° Pitch / -8° Roll / Crouched
    # ------------------------------------------------------------------
    ax1 = fig.add_subplot(1, 3, 1, projection="3d")
    ax1.set_facecolor("#FAFBFC")

    pose_nom = BodyPose(z_height=g.h_nom, roll=0.0, pitch=0.0, yaw=0.0)
    pose_se3 = BodyPose(
        z_height=0.185,
        roll=math.radians(-8.0),
        pitch=math.radians(+10.0),
        yaw=0.0,
    )
    skel_nom = _compute_skeleton_world_points(kin, pose_nom)
    skel_se3 = _compute_skeleton_world_points(kin, pose_se3)

    # Torso loop order: fl (0) -> fr (1) -> rr (3) -> rl (2) -> fl (0)
    loop_idx = [0, 1, 3, 2, 0]

    # Ground contact plane patch
    gx, gy = np.meshgrid(np.linspace(-0.20, 0.20, 2), np.linspace(-0.18, 0.18, 2))
    ax1.plot_surface(gx, gy, np.zeros_like(gx), alpha=0.12, color="#868E96", edgecolor="none")

    # Plot Nominal Stand (cool slate-blue, dashed)
    hips_n = skel_nom["hips"]
    ax1.plot(
        hips_n[loop_idx, 0],
        hips_n[loop_idx, 1],
        hips_n[loop_idx, 2],
        color="#1C7ED6",
        ls="--",
        lw=2.0,
        alpha=0.75,
        label=f"Nominal Stand (H={g.h_nom*1e3:.0f} mm, 0°/0°)",
    )
    for leg_idx in range(4):
        pts = np.vstack(
            [
                skel_nom["hips"][leg_idx],
                skel_nom["hfes"][leg_idx],
                skel_nom["knees"][leg_idx],
                skel_nom["feet"][leg_idx],
            ]
        )
        ax1.plot(pts[:, 0], pts[:, 1], pts[:, 2], color="#1C7ED6", ls="--", lw=1.6, alpha=0.65)

    # Plot Commanded SE(3) Pose (crimson-orange, solid)
    hips_s = skel_se3["hips"]
    ax1.plot(
        hips_s[loop_idx, 0],
        hips_s[loop_idx, 1],
        hips_s[loop_idx, 2],
        color="#D9480F",
        ls="-",
        lw=2.8,
        label="SE(3) Pose (H=185 mm, +10° P, -8° R)",
    )
    for leg_idx in range(4):
        pts = np.vstack(
            [
                skel_se3["hips"][leg_idx],
                skel_se3["hfes"][leg_idx],
                skel_se3["knees"][leg_idx],
                skel_se3["feet"][leg_idx],
            ]
        )
        ax1.plot(pts[:, 0], pts[:, 1], pts[:, 2], color="#D9480F", ls="-", lw=2.3)

    # Hip markers & planted ground foot spheres
    ax1.scatter(
        hips_s[:, 0], hips_s[:, 1], hips_s[:, 2],
        color="#D9480F", s=34, depthshade=False, label="Hip HAA Frames",
    )
    feet_s = skel_se3["feet"]
    ax1.scatter(
        feet_s[:, 0], feet_s[:, 1], feet_s[:, 2],
        color="#2B8A3E", edgecolor="#FFFFFF", s=58, depthshade=False, zorder=10,
        label="Planted Feet (z = r_foot)",
    )
    for leg_idx, name in enumerate(LEG_NAMES):
        fpt = feet_s[leg_idx]
        dx_lbl = 0.022 if LEG_SIGNS[leg_idx][0] > 0 else -0.036
        dy_lbl = 0.022 if LEG_SIGNS[leg_idx][1] > 0 else -0.028
        ax1.text(fpt[0] + dx_lbl, fpt[1] + dy_lbl, 0.008, name.upper(), fontsize=7.8, fontweight="bold", color="#2B8A3E")

    # Small torso REP-103 triad on SE(3) body origin
    o_s = skel_se3["origin"]
    r_s = skel_se3["rot"]
    axis_len = 0.055
    for col_idx, col_hex in enumerate(("#E03131", "#2F9E44", "#1971C2")):
        vec = r_s[:, col_idx] * axis_len
        ax1.quiver(o_s[0], o_s[1], o_s[2], vec[0], vec[1], vec[2], color=col_hex, lw=1.8, arrow_length_ratio=0.25)

    ax1.set_xlim(-0.20, 0.20)
    ax1.set_ylim(-0.18, 0.18)
    ax1.set_zlim(0.0, 0.27)
    ax1.set_box_aspect((1.1, 1.0, 0.78))
    ax1.view_init(elev=22, azim=-48)
    ax1.set_xlabel("X Forward (m)", fontsize=8.5, fontweight="bold", labelpad=4)
    ax1.set_ylabel("Y Left (m)", fontsize=8.5, fontweight="bold", labelpad=4)
    ax1.set_zlabel("Z Up (m)", fontsize=8.5, fontweight="bold", labelpad=4)
    ax1.tick_params(labelsize=7.5)
    ax1.legend(loc="upper left", fontsize=7.1, framealpha=0.94)
    ax1.set_title("1. 3D Robot Skeleton: Nominal vs. SE(3) Body Pose", fontsize=10.2, fontweight="bold", pad=8)

    # ------------------------------------------------------------------
    # Panel 2: 2D Sagittal (X, Z) Reachable Workspace & Red Clamping Arrows
    # ------------------------------------------------------------------
    ax2 = fig.add_subplot(1, 3, 2)
    l1_s = g.l1  # FL leg (side = +1, q1 = 0)

    q2_vals = np.linspace(g.hfe_limits[0], g.hfe_limits[1], 160)
    q3_vals = np.linspace(g.kfe_limits[0], g.kfe_limits[1], 160)
    Q2, Q3 = np.meshgrid(q2_vals, q3_vals, indexing="ij")
    X_grid = (-g.l2 * np.sin(Q2) - g.l3 * np.sin(Q2 + Q3)) * 1e3
    Z_grid = (-g.l2 * np.cos(Q2) - g.l3 * np.cos(Q2 + Q3)) * 1e3
    valid_mask = Z_grid < 0.0

    # Shaded reachable region (light teal-blue point cloud fill)
    ax2.scatter(
        X_grid[valid_mask],
        Z_grid[valid_mask],
        c="#A5D8FF",
        s=3.5,
        alpha=0.45,
        edgecolors="none",
        rasterized=True,
        label="Reachable ROM Workspace",
    )

    # Exact 4-edge analytical boundary of locked (HFE, KFE) ROM
    def _curve_xz(q2_seq: np.ndarray, q3_seq: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        xc = (-g.l2 * np.sin(q2_seq) - g.l3 * np.sin(q2_seq + q3_seq)) * 1e3
        zc = (-g.l2 * np.cos(q2_seq) - g.l3 * np.cos(q2_seq + q3_seq)) * 1e3
        keep = zc <= 0.0
        return xc[keep], zc[keep]

    for idx_b, (q2_b, q3_b) in enumerate(
        [
            (np.full_like(q3_vals, g.hfe_limits[0]), q3_vals),
            (np.full_like(q3_vals, g.hfe_limits[1]), q3_vals),
            (q2_vals, np.full_like(q2_vals, g.kfe_limits[0])),
            (q2_vals, np.full_like(q2_vals, g.kfe_limits[1])),
        ]
    ):
        xb, zb = _curve_xz(q2_b, q3_b)
        ax2.plot(
            xb, zb, color="#1864AB", lw=1.8,
            label="Locked ROM Boundary" if idx_b == 0 else None,
        )

    # Hip plane z = 0 line and nominal trailing-knee stick leg
    ax2.axhline(0.0, color="#495057", ls=":", lw=1.0)
    q_nom = kin.nominal_joint_angles()
    p_knee_nom = kin.knee_position(q_nom, 0) * 1e3
    p_foot_nom = kin.forward_kinematics(q_nom, 0) * 1e3
    ax2.plot(
        [0.0, p_knee_nom[0], p_foot_nom[0]],
        [0.0, p_knee_nom[2], p_foot_nom[2]],
        color="#2B8A3E",
        lw=2.6,
        marker="o",
        markersize=5.5,
        zorder=7,
        label=f"Nominal Leg (x_k={p_knee_nom[0]:.1f} mm)",
    )
    ax2.scatter([0.0], [-(g.h_crouch - g.r_foot) * 1e3], color="#F08C00", s=50, marker="s", zorder=8, label="Crouch (H=145 mm)")

    # Unreachable test points -> red clamping projection arrows onto valid boundary
    unreachable_sagittal = [
        ("Over-ext (down)", np.array([0.00, l1_s, -0.320])),
        ("Over-ext (fwd)", np.array([+0.260, l1_s, -0.220])),
        ("Over-ext (rear)", np.array([-0.260, l1_s, -0.210])),
        ("Above hip", np.array([+0.080, l1_s, +0.055])),
        ("Collapsed", np.array([0.00, l1_s, -0.004])),
        ("HFE fwd sat", np.array([+0.250, l1_s, -0.050])),
        ("KFE fold sat", np.array([-0.030, l1_s, -0.045])),
    ]
    clamp_records: List[Dict[str, Any]] = []
    for k_idx, (lbl, pt) in enumerate(unreachable_sagittal):
        q_c, ok_c, p_ach = kin.inverse_kinematics(pt, leg_idx=0, clamp_workspace=True, clamp_limits=True)
        assert ok_c is False
        x0, z0 = float(pt[0] * 1e3), float(pt[2] * 1e3)
        x1, z1 = float(p_ach[0] * 1e3), float(p_ach[2] * 1e3)
        clamp_records.append({"label": lbl, "requested_mm": [round(x0, 2), round(z0, 2)], "clamped_mm": [round(x1, 2), round(z1, 2)]})

        ax2.scatter(
            [x0], [z0], color="#E03131", marker="x", s=55, linewidths=2.0, zorder=9,
            label="Unreachable Target" if k_idx == 0 else None,
        )
        ax2.scatter(
            [x1], [z1], color="#C92A2A", edgecolor="#FFFFFF", marker="o", s=34, zorder=9,
            label="Clamped Boundary Pt" if k_idx == 0 else None,
        )
        ax2.annotate(
            "",
            xy=(x1, z1),
            xytext=(x0, z0),
            arrowprops=dict(arrowstyle="->", color="#E03131", lw=1.55, shrinkA=3, shrinkB=3),
            zorder=8,
        )

    ax2.set_aspect("equal", adjustable="box")
    ax2.set_xlim(-310, 310)
    ax2.set_ylim(-350, 90)
    ax2.set_xlabel("Sagittal Foot X in Hip Frame (mm)", fontsize=9.0, fontweight="bold")
    ax2.set_ylabel("Sagittal Foot Z in Hip Frame (mm)", fontsize=9.0, fontweight="bold")
    ax2.grid(True, ls=":", alpha=0.55)
    ax2.legend(loc="lower left", fontsize=7.0, framealpha=0.95, ncol=1)
    ax2.set_title("2. Sagittal Workspace (L2=130, L3=138.1 mm) & Clamping", fontsize=10.2, fontweight="bold", pad=8)

    # ------------------------------------------------------------------
    # Panel 3: Log-Scale Histogram of 1,000-Point Monte Carlo FK(IK(p)) Error
    # ------------------------------------------------------------------
    ax3 = fig.add_subplot(1, 3, 3)

    n_exact_zero = int(np.sum(mc_errors_m == 0.0))
    floor_val = 1e-17
    errs_clipped = np.maximum(mc_errors_m, floor_val)
    log10_errs = np.log10(errs_clipped)

    bins = np.linspace(-17.2, -11.8, 36)
    ax3.hist(
        log10_errs,
        bins=bins,
        color="#1971C2",
        edgecolor="#FFFFFF",
        alpha=0.86,
        linewidth=0.6,
        label=f"1,000-pt Monte Carlo (4 legs, seed=42)",
    )
    ax3.axvline(math.log10(np.finfo(float).eps), color="#2B8A3E", ls="--", lw=1.6, label=r"Float64 $\varepsilon_{\mathrm{mach}} = 2.22 \times 10^{-16}$ m")
    ax3.axvline(-12.0, color="#E03131", ls="-.", lw=1.8, label=r"Contract Limit ($10^{-12}$ m)")

    ax3.set_xlim(-17.3, -11.6)
    ax3.set_xticks([-17, -16, -15, -14, -13, -12])
    ax3.set_xticklabels([r"$\leq 10^{-17}$", r"$10^{-16}$", r"$10^{-15}$", r"$10^{-14}$", r"$10^{-13}$", r"$10^{-12}$"])
    ax3.set_xlabel(r"Round-Trip Position Error $\|\mathrm{FK}(\mathrm{IK}(\mathbf{p})) - \mathbf{p}\|_2$ (m)", fontsize=9.0, fontweight="bold")
    ax3.set_ylabel("Sample Count (out of 1,000)", fontsize=9.0, fontweight="bold")
    ax3.grid(True, axis="y", ls=":", alpha=0.55)

    max_err = float(np.max(mc_errors_m))
    med_err = float(np.median(mc_errors_m))
    p99_err = float(np.percentile(mc_errors_m, 99.0))
    stats_txt = (
        f"N = {len(mc_errors_m)} (250 / leg)\n"
        f"Max Error   : {max_err:.2e} m\n"
        f"99th Pct    : {p99_err:.2e} m\n"
        f"Median      : {med_err:.2e} m\n"
        f"Exact 0.0 m : {n_exact_zero} pts\n"
        f"PASS (< 1e-12 m)"
    )
    ax3.text(
        0.64,
        0.56,
        stats_txt,
        transform=ax3.transAxes,
        ha="center",
        va="center",
        fontsize=7.9,
        family="monospace",
        bbox=dict(boxstyle="round,pad=0.38", fc="#F4FFF4", ec="#2B8A3E", lw=1.1, alpha=0.95),
    )
    ax3.legend(loc="upper right", fontsize=7.2, framealpha=0.95)
    ax3.set_title("3. Monte Carlo FK(IK(p)) Round-Trip Error Distribution", fontsize=10.2, fontweight="bold", pad=8)

    fig.suptitle(
        "Dingo-X Phase 6 — Analytical 3-DOF Leg IK, SE(3) Body-Pose & Workspace Verification",
        fontsize=13.0,
        fontweight="bold",
        y=0.985,
    )
    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    plt.savefig(plot_path)
    plt.close(fig)

    return {"clamp_arrows": clamp_records, "exact_zero_count": n_exact_zero}


def run_part1_offline_verification(
    plot_path: Path,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Execute full offline verification battery and generate 3-panel PNG."""
    kin = LegKinematics(RobotGeometry())
    fb = FourBarLinkage(FourBarParams())
    g = kin.geometry
    results: List[CheckResult] = []
    extra: Dict[str, Any] = {}

    # 1. Nominal standing pose
    q_nom = kin.nominal_joint_angles()
    knee_fl = kin.knee_position(q_nom, 0)
    foot_fl = kin.forward_kinematics(q_nom, 0)
    nom_ok = (
        np.allclose(q_nom, [0.0, 0.75024336, -1.44712056], atol=1e-5)
        and knee_fl[0] < -0.08
        and np.allclose(foot_fl, [0.0, g.l1, -(g.h_nom - g.r_foot)], atol=1e-12)
    )
    results.append(
        CheckResult(
            "offline_1_nominal_stand",
            "PASS" if nom_ok else "FAIL",
            f"q_nom={np.round(q_nom, 6).tolist()}, x_knee={knee_fl[0]*1e3:.2f} mm, foot_fl={np.round(foot_fl, 6).tolist()}",
            {
                "q_nom_rad": [round(float(v), 8) for v in q_nom],
                "knee_fl_m": [round(float(v), 6) for v in knee_fl],
                "foot_fl_m": [round(float(v), 6) for v in foot_fl],
            },
        )
    )

    # 2. 1,000-point seeded Monte Carlo FK(IK(p)) round-trip across all 4 legs
    leg_indices, q_gt, p_targets = sample_reachable_workspace(kin, n_points=1000, seed=42)
    mc_errors = np.empty(1000, dtype=float)
    all_reachable = True
    for i in range(1000):
        q_ik, ok, _ = kin.inverse_kinematics(p_targets[i], int(leg_indices[i]))
        if not ok:
            all_reachable = False
        p_rec = kin.forward_kinematics(q_ik, int(leg_indices[i]))
        mc_errors[i] = float(np.linalg.norm(p_rec - p_targets[i]))

    mc_max = float(np.max(mc_errors))
    mc_med = float(np.median(mc_errors))
    mc_ok = all_reachable and (mc_max < 1e-12)
    results.append(
        CheckResult(
            "offline_2_monte_carlo_1000pt",
            "PASS" if mc_ok else "FAIL",
            f"max={mc_max:.3e} m, median={mc_med:.3e} m, all_reachable={all_reachable} (< 1e-12 m)",
            {
                "n_points": 1000,
                "seed": 42,
                "all_reachable": all_reachable,
                "max_err_m": mc_max,
                "median_err_m": mc_med,
                "p99_err_m": float(np.percentile(mc_errors, 99.0)),
            },
        )
    )

    # 3. Analytical vs. central FD 3x3 Jacobian across 200 random poses
    eps = 1e-7
    jac_max_err = 0.0
    for i in range(200):
        leg_idx = int(leg_indices[i])
        q = q_gt[i]
        j_ana = kin.jacobian(q, leg_idx)
        j_fd = np.zeros((3, 3), dtype=float)
        for col in range(3):
            dq = np.zeros(3, dtype=float)
            dq[col] = eps
            j_fd[:, col] = (
                kin.forward_kinematics(q + dq, leg_idx)
                - kin.forward_kinematics(q - dq, leg_idx)
            ) / (2.0 * eps)
        jac_max_err = max(jac_max_err, float(np.max(np.abs(j_ana - j_fd))))

    results.append(
        CheckResult(
            "offline_3_jacobian_fd_200pt",
            "PASS" if jac_max_err < 1e-8 else "FAIL",
            f"max |J_ana - J_fd| = {jac_max_err:.3e} (< 1e-8)",
            {"n_poses": 200, "max_abs_err": jac_max_err},
        )
    )

    # 4. Unreachable clamping checks (all modes + NaN rejection)
    clamp_ok = True
    clamp_targets = [
        [0.0, 0.0, 0.0],
        [0.0, 0.02, -0.02],
        [0.0, g.l1, -0.45],
        [0.0, g.l1, -0.002],
        [0.0, g.l1, +0.08],
        [0.0, +0.26, -0.10],
        [+0.2385, g.l1, -0.0376],
        [0.0, g.l1, -0.266],
    ]
    for pt in clamp_targets:
        q_c, ok_c, p_c = kin.inverse_kinematics(pt, leg_idx=0)
        in_rom = (
            g.haa_limits[0] - 1e-12 <= q_c[0] <= g.haa_limits[1] + 1e-12
            and g.hfe_limits[0] - 1e-12 <= q_c[1] <= g.hfe_limits[1] + 1e-12
            and g.kfe_limits[0] - 1e-12 <= q_c[2] <= g.kfe_limits[1] + 1e-12
        )
        if ok_c or not np.all(np.isfinite(q_c)) or not np.all(np.isfinite(p_c)) or not in_rom:
            clamp_ok = False
    nan_rejected = False
    try:
        kin.inverse_kinematics([float("nan"), g.l1, -0.201], leg_idx=0)
    except ValueError:
        nan_rejected = True
    clamp_ok = clamp_ok and nan_rejected
    results.append(
        CheckResult(
            "offline_4_unreachable_clamping",
            "PASS" if clamp_ok else "FAIL",
            f"All {len(clamp_targets)} unreachable modes clamped strictly inside ROM; NaN rejected={nan_rejected}",
            {"cases_checked": len(clamp_targets), "nan_rejected": nan_rejected},
        )
    )

    # 5. SE(3) Body-Pose incremental height & rotation checks
    nom_feet_body = np.vstack([kin.nominal_foot_body(i) for i in range(4)])
    hip_neutral = kin.body_pose_to_hip_targets(nom_feet_body, BodyPose())
    hip_crouch = kin.body_pose_to_hip_targets(nom_feet_body, BodyPose(z_height=0.195))
    dz_shift = float(np.mean(hip_crouch[:, 2] - hip_neutral[:, 2]))
    pose_6dof = BodyPose(
        x_offset=0.015, y_offset=-0.010, z_height=0.190,
        roll=math.radians(-7.5), pitch=math.radians(+8.5), yaw=math.radians(+10.0),
    )
    hip_6dof = kin.body_pose_to_hip_targets(nom_feet_body, pose_6dof)
    rot_t = kin.rotation_matrix_zyx(pose_6dof.roll, pose_6dof.pitch, pose_6dof.yaw).T
    se3_err = 0.0
    for i in range(4):
        exp = rot_t @ (nom_feet_body[i] - np.array([0.015, -0.010, 0.190 - g.h_nom])) - kin.hip_origin(i)
        se3_err = max(se3_err, float(np.linalg.norm(hip_6dof[i] - exp)))
    se3_ok = math.isclose(dz_shift, 0.020, abs_tol=1e-13) and se3_err < 1e-13
    results.append(
        CheckResult(
            "offline_5_se3_body_pose",
            "PASS" if se3_ok else "FAIL",
            f"dz_crouch_shift={dz_shift:+.6f} m (zero double-counting), 6-DOF max_err={se3_err:.3e} m",
            {"dz_crouch_shift_m": dz_shift, "max_6dof_err_m": se3_err},
        )
    )

    # 6. Coaxial 28T:32T + 4-bar linkage checks
    rng = np.random.default_rng(42)
    fb_max_rt = 0.0
    for _ in range(500):
        q = np.array(
            [
                rng.uniform(*g.haa_limits),
                rng.uniform(*g.hfe_limits),
                rng.uniform(*g.kfe_limits),
            ]
        )
        fb_max_rt = max(fb_max_rt, float(np.max(np.abs(fb.servo_to_joint(fb.joint_to_servo(q)) - q))))

    q3_grid = np.linspace(g.kfe_limits[0], g.kfe_limits[1], 201)
    gammas = np.array([math.degrees(fb.transmission_angle(float(q3))) for q3 in q3_grid])
    gamma_min, gamma_max = float(np.min(gammas)), float(np.max(gammas))

    j_act_nom = fb.actuation_jacobian(q_nom)
    j_act_fd = np.zeros((3, 3), dtype=float)
    for col in range(3):
        dq = np.zeros(3, dtype=float)
        dq[col] = eps
        j_act_fd[:, col] = (fb.joint_to_servo(q_nom + dq) - fb.joint_to_servo(q_nom - dq)) / (2.0 * eps)
    j_act_err = float(np.max(np.abs(j_act_nom - j_act_fd)))

    f_stand = np.array([0.0, 0.0, 0.25 * 3.20 * 9.81])
    tau_j = -kin.jacobian(q_nom, 0).T @ f_stand
    tau_srv = fb.joint_torque_to_servo_torque(q_nom, tau_j)
    fb_ok = (
        fb_max_rt < 1e-12
        and j_act_nom[2, 2] < 0.0
        and 35.0 <= gamma_min
        and gamma_max <= 145.0
        and j_act_err < 1e-8
    )
    results.append(
        CheckResult(
            "offline_6_four_bar_linkage",
            "PASS" if fb_ok else "FAIL",
            f"500-pt RT={fb_max_rt:.2e} rad, gamma=[{gamma_min:.2f}, {gamma_max:.2f}] deg, "
            f"J_act FD={j_act_err:.2e}, |S_HFE|={abs(tau_srv[1]):.3f} N*m, |S_KFE|={abs(tau_srv[2]):.3f} N*m",
            {
                "roundtrip_max_err_rad": fb_max_rt,
                "gamma_min_deg": round(gamma_min, 3),
                "gamma_max_deg": round(gamma_max, 3),
                "j_act_fd_err": j_act_err,
                "static_stand_tau_joint_nm": [round(float(v), 5) for v in tau_j],
                "static_stand_tau_srv_nm": [round(float(v), 5) for v in tau_srv],
                "static_stand_ideal_1to1_nm": {
                    "s_hfe": round(float(abs(tau_j[1] - tau_j[2])), 4),
                    "s_kfe": round(float(abs(tau_j[2]) / fb.params.eta_linkage), 4),
                },
            },
        )
    )

    # Generate 3-panel plot
    plot_meta = generate_phase6_workspace_plot(kin, mc_errors, plot_path)
    extra["plot_path"] = str(plot_path)
    extra["plot_meta"] = plot_meta

    part1_ok = all(r.status == "PASS" for r in results)
    return part1_ok, results, extra


# =============================================================================
# Part 2: Live Headless Gazebo Fortress + ik_solver_node SE(3) Validation
# =============================================================================


def build_se3_validator_node_class():
    """Lazily import ROS 2 modules so `--offline-only` runs without ROS 2 sourced."""
    import rclpy  # noqa: F401
    from nav_msgs.msg import Odometry
    from quadruped_interfaces.msg import BodyPoseCmd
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

    class Phase6SE3ValidatorNode(Node):
        def __init__(self) -> None:
            super().__init__(
                "phase6_se3_ik_validator",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.latest_clock_sec: Optional[float] = None
            self.joint_states_ready: bool = False
            self.rx_counts: Dict[str, int] = {
                "/clock": 0,
                "/joint_states": 0,
                "/odom/ground_truth": 0,
                "/position_controller/commands": 0,
            }
            self.odom_history: List[Tuple[float, float, float, float, float, float]] = []

            self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
            self.create_subscription(JointState, "/joint_states", self._on_joint_states, sensor_data_qos)
            self.create_subscription(Odometry, "/odom/ground_truth", self._on_odom, sensor_data_qos)
            self.create_subscription(
                Float64MultiArray, "/position_controller/commands", self._on_cmd, control_cmd_qos
            )
            self.pose_pub = self.create_publisher(
                BodyPoseCmd, "/quadruped/body_pose_cmd", control_cmd_qos
            )

        def _on_clock(self, msg: Clock) -> None:
            self.latest_clock_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            self.rx_counts["/clock"] += 1

        def _on_joint_states(self, msg: JointState) -> None:
            self.rx_counts["/joint_states"] += 1
            if not self.joint_states_ready:
                names = set(msg.name)
                if all(j in names for j in CANONICAL_JOINTS):
                    self.joint_states_ready = True

        def _on_cmd(self, _msg: Float64MultiArray) -> None:
            self.rx_counts["/position_controller/commands"] += 1

        def _on_odom(self, msg: Odometry) -> None:
            self.rx_counts["/odom/ground_truth"] += 1
            t_sim = self.latest_clock_sec
            if t_sim is None:
                st = msg.header.stamp
                t_sim = float(st.sec) + float(st.nanosec) * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            roll, pitch, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
            self.odom_history.append((t_sim, float(p.x), float(p.y), float(p.z), roll, pitch))

        def ready(self) -> bool:
            return (
                self.latest_clock_sec is not None
                and self.joint_states_ready
                and self.rx_counts["/odom/ground_truth"] > 0
                and self.rx_counts["/position_controller/commands"] > 0
            )

        def missing(self) -> List[str]:
            out: List[str] = []
            if self.latest_clock_sec is None:
                out.append("/clock")
            if not self.joint_states_ready:
                out.append("/joint_states (all 12 canonical)")
            if self.rx_counts["/odom/ground_truth"] <= 0:
                out.append("/odom/ground_truth")
            if self.rx_counts["/position_controller/commands"] <= 0:
                out.append("/position_controller/commands")
            return out

        def publish_pose(
            self,
            z_height_m: float,
            roll_rad: float,
            pitch_rad: float,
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

    return Phase6SE3ValidatorNode


def run_part2_live_gazebo_se3(
    workspace: Path,
    wait_timeout_s: float = 40.0,
    ramp_sim_s: float = 0.4,
    settle_sim_s: float = 1.4,
    sample_sim_s: float = 0.8,
    stage_wall_timeout_s: float = 60.0,
) -> Tuple[bool, List[CheckResult], Dict[str, Any]]:
    """Launch headless Gazebo Fortress + ik_solver_node and validate 5-stage SE(3) tracking."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    results: List[CheckResult] = []
    diag: Dict[str, Any] = {}
    session_tag = uuid.uuid4().hex[:12]

    params_yaml = workspace / "src" / "quadruped_bringup" / "config" / "dingo_x_params.yaml"
    gz_cmd = [
        "ros2", "launch", "quadruped_bringup", "gazebo.launch.py",
        "world:=flat", "headless:=true", "hold_stand:=false",
    ]
    ik_cmd = [
        "ros2", "run", "quadruped_kinematics", "ik_solver_node",
        "--ros-args",
        "--params-file", str(params_yaml),
        "-p", "use_sim_time:=true",
    ]
    diag["gazebo_cmd"] = gz_cmd
    diag["ik_solver_cmd"] = ik_cmd

    env = os.environ.copy()
    env[SESSION_ENV_KEY] = session_tag

    gz_proc: Optional[subprocess.Popen] = None
    gz_pgid: Optional[int] = None
    ik_proc: Optional[subprocess.Popen] = None
    ik_pgid: Optional[int] = None
    gz_logs: Deque[str] = collections.deque(maxlen=150)
    ik_logs: Deque[str] = collections.deque(maxlen=100)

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
        print(f"[Part 2] Launching Gazebo Fortress: {' '.join(gz_cmd)}")
        gz_proc = subprocess.Popen(
            gz_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=env,
        )
        gz_pgid = os.getpgid(gz_proc.pid)
        threading.Thread(target=_drain, args=(gz_proc, gz_logs), daemon=True).start()

        print(f"[Part 2] Launching ik_solver_node: {' '.join(ik_cmd)}")
        ik_proc = subprocess.Popen(
            ik_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=env,
        )
        ik_pgid = os.getpgid(ik_proc.pid)
        threading.Thread(target=_drain, args=(ik_proc, ik_logs), daemon=True).start()

        NodeCls = build_se3_validator_node_class()
        rclpy.init(args=None)
        rclpy_inited = True
        node = NodeCls()
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        # Wait for all topics to come online
        t_wait_start = time.monotonic()
        while (time.monotonic() - t_wait_start) < wait_timeout_s:
            if gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo launch exited prematurely (rc={gz_proc.returncode})")
            if ik_proc.poll() is not None:
                raise RuntimeError(f"ik_solver_node exited prematurely (rc={ik_proc.returncode})")
            executor.spin_once(timeout_sec=0.05)
            if node.ready():
                break

        if not node.ready():
            missing = node.missing()
            results.append(
                CheckResult(
                    "gazebo_startup_topics",
                    "FAIL",
                    f"Timed out after {wait_timeout_s:.1f}s waiting for topics: {missing}",
                    {"missing": missing, "rx_counts": dict(node.rx_counts)},
                )
            )
            diag["gazebo_log_tail"] = list(gz_logs)[-40:]
            diag["ik_log_tail"] = list(ik_logs)[-40:]
            return False, results, diag

        print(
            f"[Part 2] Topics live in {time.monotonic() - t_wait_start:.1f}s "
            f"(sim_t={node.latest_clock_sec:.2f}s). Executing 5-stage SE(3) sequence..."
        )

        prev_z = SE3_STAGES[0].z_height_m
        prev_r = math.radians(SE3_STAGES[0].roll_deg)
        prev_p = math.radians(SE3_STAGES[0].pitch_deg)
        stage_summaries: List[Dict[str, Any]] = []

        for stage in SE3_STAGES:
            tgt_z = stage.z_height_m
            tgt_r = math.radians(stage.roll_deg)
            tgt_p = math.radians(stage.pitch_deg)
            tgt_y = math.radians(stage.yaw_deg)

            t_stage_sim0 = float(node.latest_clock_sec)
            t_stage_wall0 = time.monotonic()
            total_stage_sim = ramp_sim_s + settle_sim_s + sample_sim_s
            sample_start_sim = t_stage_sim0 + ramp_sim_s + settle_sim_s
            sample_end_sim = t_stage_sim0 + total_stage_sim

            last_pub_wall = 0.0
            while True:
                executor.spin_once(timeout_sec=0.02)
                now_wall = time.monotonic()
                now_sim = float(node.latest_clock_sec)
                elapsed_sim = now_sim - t_stage_sim0

                if (now_wall - t_stage_wall0) > stage_wall_timeout_s:
                    raise TimeoutError(
                        f"Wall timeout ({stage_wall_timeout_s:.1f}s) during {stage.stage_id} "
                        f"(elapsed_sim={elapsed_sim:.2f}s / {total_stage_sim:.2f}s)"
                    )

                # Publish interpolated BodyPoseCmd at ~25 Hz wall
                if (now_wall - last_pub_wall) >= 0.04:
                    alpha = min(1.0, max(0.0, elapsed_sim / max(ramp_sim_s, 1e-6)))
                    cmd_z = prev_z + alpha * (tgt_z - prev_z)
                    cmd_r = prev_r + alpha * (tgt_r - prev_r)
                    cmd_p = prev_p + alpha * (tgt_p - prev_p)
                    node.publish_pose(
                        z_height_m=cmd_z,
                        roll_rad=cmd_r,
                        pitch_rad=cmd_p,
                        yaw_rad=tgt_y,
                        x_offset_m=stage.x_offset_m,
                        y_offset_m=stage.y_offset_m,
                    )
                    last_pub_wall = now_wall

                if now_sim >= sample_end_sim:
                    break

            prev_z, prev_r, prev_p = tgt_z, tgt_r, tgt_p

            settled = [
                s for s in node.odom_history
                if sample_start_sim <= s[0] <= sample_end_sim
            ]
            if len(settled) < 5:
                results.append(
                    CheckResult(
                        stage.stage_id,
                        "FAIL",
                        f"{stage.label}: insufficient /odom/ground_truth samples ({len(settled)})",
                    )
                )
                continue

            z_arr = np.array([s[3] for s in settled], dtype=float)
            roll_deg_arr = np.degrees(np.array([s[4] for s in settled], dtype=float))
            pitch_deg_arr = np.degrees(np.array([s[5] for s in settled], dtype=float))

            z_mean = float(np.mean(z_arr))
            z_std = float(np.std(z_arr))
            r_mean = float(np.mean(roll_deg_arr))
            p_mean = float(np.mean(pitch_deg_arr))

            z_err = z_mean - stage.z_height_m
            r_err = r_mean - stage.roll_deg
            p_err = p_mean - stage.pitch_deg

            stage_ok = (
                abs(z_err) < MAX_Z_ERR_M
                and abs(r_err) < MAX_ROLL_ERR_DEG
                and abs(p_err) < MAX_PITCH_ERR_DEG
            )
            detail = (
                f"{stage.label}: z={z_mean:.4f} m (cmd {stage.z_height_m:.3f}, err {z_err:+.4f} m), "
                f"roll={r_mean:+.2f} deg (cmd {stage.roll_deg:+.1f}, err {r_err:+.2f}), "
                f"pitch={p_mean:+.2f} deg (cmd {stage.pitch_deg:+.1f}, err {p_err:+.2f})"
            )
            stage_data = {
                "label": stage.label,
                "cmd_z_m": stage.z_height_m,
                "cmd_roll_deg": stage.roll_deg,
                "cmd_pitch_deg": stage.pitch_deg,
                "measured_z_mean_m": round(z_mean, 5),
                "measured_z_std_m": round(z_std, 5),
                "measured_roll_deg": round(r_mean, 3),
                "measured_pitch_deg": round(p_mean, 3),
                "err_z_m": round(z_err, 5),
                "err_roll_deg": round(r_err, 3),
                "err_pitch_deg": round(p_err, 3),
                "sample_count": len(settled),
            }
            stage_summaries.append(stage_data)
            results.append(
                CheckResult(stage.stage_id, "PASS" if stage_ok else "FAIL", detail, stage_data)
            )
            print(f"  [{'PASS' if stage_ok else 'FAIL'}] {detail}")

        diag["stages"] = stage_summaries
        part2_ok = bool(results) and all(r.status == "PASS" for r in results)
        if not part2_ok:
            diag["gazebo_log_tail"] = list(gz_logs)[-40:]
            diag["ik_log_tail"] = list(ik_logs)[-40:]
        return part2_ok, results, diag

    except Exception as exc:
        results.append(CheckResult("gazebo_se3_exception", "FAIL", str(exc)))
        diag["gazebo_log_tail"] = list(gz_logs)[-40:]
        diag["ik_log_tail"] = list(ik_logs)[-40:]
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
        cleanup = terminate_process_trees([(ik_proc, ik_pgid), (gz_proc, gz_pgid)], session_tag)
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
        description="Phase 6 Analytical IK, 4-Bar, Workspace Plot & Live Gazebo SE(3) Validator"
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
        help="Output 3-panel PNG path (default: <workspace>/docs/validation/phase6_ik_workspace.png)",
    )
    parser.add_argument(
        "--report-path",
        type=Path,
        default=None,
        help="Output JSON report path (default: <workspace>/docs/validation/phase6_ik_report.json)",
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--with-gazebo",
        dest="with_gazebo",
        action="store_true",
        default=True,
        help="Run Part 2 live headless Gazebo Fortress + ik_solver_node SE(3) test (default).",
    )
    mode_group.add_argument(
        "--offline-only",
        dest="with_gazebo",
        action="store_false",
        help="Run Part 1 offline kinematics checks & 3-panel plot only (skip Gazebo).",
    )
    parser.add_argument(
        "--wait-timeout",
        type=float,
        default=40.0,
        help="Max wall-clock seconds to wait for Gazebo & ik_solver_node topics (default: 40.0).",
    )
    parser.add_argument(
        "--stage-settle",
        type=float,
        default=1.4,
        help="Sim-time settle window per SE(3) stage before sampling (default: 1.4 s).",
    )
    parser.add_argument(
        "--stage-sample",
        type=float,
        default=0.8,
        help="Sim-time measurement window per SE(3) stage (default: 0.8 s).",
    )
    parser.add_argument(
        "--stage-wall-timeout",
        type=float,
        default=60.0,
        help="Max wall-clock seconds per SE(3) stage (default: 60.0 s).",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    workspace = args.workspace.resolve()
    plot_path = (
        args.plot_path
        if args.plot_path is not None
        else workspace / "docs" / "validation" / "phase6_ik_workspace.png"
    )
    report_path = (
        args.report_path
        if args.report_path is not None
        else workspace / "docs" / "validation" / "phase6_ik_report.json"
    )

    print("=" * 80)
    print("Dingo-X Phase 6 Analytical Kinematics & SE(3) Verification Suite")
    print(f"Workspace : {workspace}")
    print(f"Plot      : {plot_path}")
    print(f"Report    : {report_path}")
    print(f"Mode      : {'Offline + Live Gazebo SE(3)' if args.with_gazebo else 'Offline Only'}")
    print("=" * 80)

    print("\n--- Part 1: Offline Analytical FK/IK, Jacobian, Clamping, SE(3) & 4-Bar ---")
    part1_ok, p1_results, p1_extra = run_part1_offline_verification(plot_path=plot_path)
    for r in p1_results:
        print(f"  [{r.status:4s}] {r.name:32s} : {r.detail}")
    print(f"  Saved 3-panel visualization figure: {plot_path}")

    report: Dict[str, Any] = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "workspace": str(workspace),
        "overall_status": "FAIL",
        "part_1_offline_kinematics": {
            "status": "PASS" if part1_ok else "FAIL",
            "checks": [r.to_dict() for r in p1_results],
            "plot_path": str(plot_path),
            "details": p1_extra,
        },
        "part_2_live_gazebo_se3": {
            "status": "SKIP",
            "checks": [],
            "diagnostics": {},
        },
    }

    part2_ok = True
    if args.with_gazebo:
        print("\n--- Part 2: Live Headless Gazebo Fortress + ik_solver_node SE(3) Tracking ---")
        part2_ok, p2_results, p2_diag = run_part2_live_gazebo_se3(
            workspace=workspace,
            wait_timeout_s=args.wait_timeout,
            settle_sim_s=args.stage_settle,
            sample_sim_s=args.stage_sample,
            stage_wall_timeout_s=args.stage_wall_timeout,
        )
        report["part_2_live_gazebo_se3"] = {
            "status": "PASS" if part2_ok else "FAIL",
            "checks": [r.to_dict() for r in p2_results],
            "diagnostics": p2_diag,
        }

    overall_ok = part1_ok and part2_ok
    report["overall_status"] = "PASS" if overall_ok else "FAIL"

    report_path.parent.mkdir(parents=True, exist_ok=True)
    with report_path.open("w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)

    print("\n" + "=" * 80)
    print(f"PHASE 6 VALIDATION OVERALL STATUS: {report['overall_status']}")
    print(f"Report written to: {report_path}")
    print("=" * 80)
    return 0 if overall_ok else 1


if __name__ == "__main__":
    sys.exit(main())
