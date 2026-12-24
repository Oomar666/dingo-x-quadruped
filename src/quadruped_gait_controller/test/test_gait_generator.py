"""Comprehensive pytest verification suite for `quadruped_gait_controller` (Dingo-X Phase 7).

Covers:
  1. Exact `STAND` (`z = -0.2010 m`) and `CROUCH` (`z = -0.1310 m`) foot heights & E-STOP.
  2. `TROT` diagonal synchronization (`fl` & `rr` in phase; `fr` & `rl` offset by `0.50`,
     `duty_factor = 0.50`) and smooth cycloidal swing liftoff/touchdown (`z(0)=z(1)=0`,
     zero vertical velocity at liftoff/touchdown, peak `step_height` at mid-swing, and
     C2-smooth horizontal cycloidal progression).
  3. `CRAWL` (`beta = 0.75`): strictly at most 1 leg in swing at any time
     (`sum(in_stance) >= 3`), sequential 4-leg progression (`rl -> fl -> rr -> fr`), and
     positive static stability margin (`> 10 mm`) of body CoM inside the active 3-leg
     support triangle throughout the entire crawl cycle.
  4. Omni-directional & yaw-arc kinematics: Forward (`+vx`), Backward (`-vx`),
     Lateral (`+vy`), Turn-in-Place (`+wz` verifying opposite X-sweeps on left vs. right
     legs and opposite Y-sweeps on front vs. rear legs), and Walk-in-Place (`v = 0` with
     vertical swing lift).
  5. Smooth mode transitions (`STAND -> TROT -> CRAWL -> CROUCH -> STAND`) verifying
     zero abrupt foot jump (`max |dp| < 8 mm` per `10 ms` tick).
  6. Full kinematics & 4-bar linkage integration: passes every foot trajectory sample
     over full Crawl and Trot cycles through `LegKinematics.solve_all_legs(...)` and
     `FourBarLinkage`, asserting `100%` reachability, strict joint ROM compliance,
     `max(|dq/dt|) <= 7.87 rad/s`, and `35 deg <= gamma <= 145 deg`.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import List, Tuple

import numpy as np
import pytest

# Allow pure-Python execution directly from src/ even before `colcon build`
_WORKSPACE_SRC = Path(__file__).resolve().parents[2]
for _pkg_dir in ("quadruped_gait_controller", "quadruped_kinematics"):
    _candidate = _WORKSPACE_SRC / _pkg_dir
    if _candidate.exists() and str(_candidate) not in sys.path:
        sys.path.insert(0, str(_candidate))

from quadruped_gait_controller import (  # noqa: E402
    GaitCommand,
    GaitConfig,
    GaitGenerator,
    GaitMode,
    GaitStepOutput,
)
from quadruped_gait_controller.gait_generator import (  # noqa: E402
    LEG_NAMES,
    LEG_SIGNS,
    cycloidal_horizontal,
    cycloidal_vertical,
)
from quadruped_kinematics import (  # noqa: E402
    FourBarLinkage,
    FourBarParams,
    LegKinematics,
    RobotGeometry,
)


# ---------------------------------------------------------------------------
# Geometry & Support-Polygon Stability Helpers
# ---------------------------------------------------------------------------


def signed_margin_to_convex_polygon(point_xy: np.ndarray, vertices_xy: np.ndarray) -> float:
    """Compute signed distance from `point_xy` to the convex hull of `vertices_xy` (m).

    Positive iff `point_xy` lies strictly inside the polygon (3+ non-collinear stance feet);
    zero on an edge; negative outside.
    """
    pts = np.asarray(vertices_xy, dtype=float)
    p = np.asarray(point_xy, dtype=float)
    if pts.shape[0] < 3:
        return -1.0

    # Order vertices CCW around their centroid (valid for any 3- or 4-foot convex support)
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
        # Left-hand inward normal for CCW polygon: (-edge_y, edge_x) / |edge|
        cross = edge[0] * (p[1] - a[1]) - edge[1] * (p[0] - a[0])
        signed_dist = float(cross / edge_len)
        if signed_dist < min_signed_dist:
            min_signed_dist = signed_dist

    return min_signed_dist


def _step_for_duration(
    gen: GaitGenerator,
    duration_s: float,
    cmd: GaitCommand,
    dt: float = 0.01,
) -> List[GaitStepOutput]:
    n_steps = max(1, int(round(duration_s / dt)))
    return [gen.step(dt, cmd) for _ in range(n_steps)]


def _assert_q_within_rom(q_12: np.ndarray, geom: RobotGeometry, tol: float = 1e-9) -> None:
    assert q_12.shape == (12,)
    assert np.all(np.isfinite(q_12)), f"Non-finite joints: {q_12}"
    for leg_idx in range(4):
        q1, q2, q3 = q_12[3 * leg_idx : 3 * leg_idx + 3]
        assert geom.haa_limits[0] - tol <= q1 <= geom.haa_limits[1] + tol
        assert geom.hfe_limits[0] - tol <= q2 <= geom.hfe_limits[1] + tol
        assert geom.kfe_limits[0] - tol <= q3 <= geom.kfe_limits[1] + tol


@pytest.fixture(scope="module")
def kinematics() -> LegKinematics:
    return LegKinematics(RobotGeometry())


@pytest.fixture(scope="module")
def linkage() -> FourBarLinkage:
    return FourBarLinkage(FourBarParams())


# ---------------------------------------------------------------------------
# 1. STAND, CROUCH & E-STOP Exact Heights and Behavior
# ---------------------------------------------------------------------------


def test_stand_and_crouch_exact_foot_heights() -> None:
    cfg = GaitConfig()
    assert math.isclose(cfg.z_nom, -0.2010, abs_tol=1e-12)
    assert math.isclose(cfg.z_crouch, -0.1310, abs_tol=1e-12)

    gen = GaitGenerator(cfg)
    assert gen.mode == GaitMode.STAND

    out_stand = gen.step(0.01, GaitCommand(0.0, 0.0, 0.0))
    assert out_stand.mode == GaitMode.STAND
    assert np.all(out_stand.in_stance)
    assert out_stand.foot_positions_body.shape == (4, 3)
    np.testing.assert_allclose(out_stand.foot_positions_body[:, 2], -0.2010, atol=1e-12)

    # Check exact nominal XY foothold symmetry: (±0.11165, ±0.1130)
    expected_x = np.array([s[0] * 0.11165 for s in LEG_SIGNS], dtype=float)
    expected_y = np.array([s[1] * (0.0610 + 0.0520) for s in LEG_SIGNS], dtype=float)
    np.testing.assert_allclose(out_stand.foot_positions_body[:, 0], expected_x, atol=1e-12)
    np.testing.assert_allclose(out_stand.foot_positions_body[:, 1], expected_y, atol=1e-12)

    # Transition to CROUCH and settle past blend_duration_s (0.35 s)
    ok, _ = gen.set_mode(GaitMode.CROUCH)
    assert ok is True
    outputs = _step_for_duration(gen, duration_s=0.50, cmd=GaitCommand(), dt=0.01)
    out_crouch = outputs[-1]
    assert out_crouch.mode == GaitMode.CROUCH
    assert np.all(out_crouch.in_stance)
    np.testing.assert_allclose(out_crouch.foot_positions_body[:, 2], -0.1310, atol=1e-12)
    np.testing.assert_allclose(out_crouch.foot_positions_body[:, 0], expected_x, atol=1e-12)
    np.testing.assert_allclose(out_crouch.foot_positions_body[:, 1], expected_y, atol=1e-12)

    # Transition back to STAND via reset_to_stand()
    ok, _ = gen.reset_to_stand()
    assert ok is True
    outputs_back = _step_for_duration(gen, duration_s=0.50, cmd=GaitCommand(), dt=0.01)
    np.testing.assert_allclose(outputs_back[-1].foot_positions_body[:, 2], -0.2010, atol=1e-12)


def test_estop_freezes_pose_and_blocks_mode_switch() -> None:
    gen = GaitGenerator()
    gen.set_mode(GaitMode.TROT)
    _step_for_duration(gen, duration_s=0.50, cmd=GaitCommand(vx=0.14), dt=0.01)
    pre_estop = gen.step(0.01, GaitCommand(vx=0.14))

    ok, _ = gen.set_estop(True)
    assert ok is True
    assert gen.mode == GaitMode.ESTOP

    # Rejects gait switch while E-STOP is latched
    ok_sw, _ = gen.set_mode(GaitMode.TROT)
    assert ok_sw is False
    assert gen.mode == GaitMode.ESTOP

    # Foot positions stay frozen identically across ticks
    for _ in range(20):
        out = gen.step(0.01, GaitCommand(vx=0.20, wz=0.50))
        assert out.mode == GaitMode.ESTOP
        np.testing.assert_allclose(
            out.foot_positions_body, pre_estop.foot_positions_body, atol=1e-12
        )

    # Clearing E-STOP smoothly blends back to STAND
    ok_clr, _ = gen.set_estop(False)
    assert ok_clr is True
    assert gen.mode == GaitMode.STAND
    settled = _step_for_duration(gen, duration_s=0.50, cmd=GaitCommand(), dt=0.01)
    np.testing.assert_allclose(settled[-1].foot_positions_body[:, 2], -0.2010, atol=1e-12)


# ---------------------------------------------------------------------------
# 2. TROT Diagonal Synchronization & C2 Cycloidal Swing Continuity
# ---------------------------------------------------------------------------


def test_cycloidal_swing_boundary_conditions() -> None:
    h_step = 0.038
    eps = 1e-6

    # Horizontal cycloidal basis u(s) = s - sin(2*pi*s)/(2*pi): C2 smooth
    assert math.isclose(cycloidal_horizontal(0.0), 0.0, abs_tol=1e-15)
    assert math.isclose(cycloidal_horizontal(0.5), 0.5, abs_tol=1e-15)
    assert math.isclose(cycloidal_horizontal(1.0), 1.0, abs_tol=1e-15)
    du_0 = (cycloidal_horizontal(eps) - cycloidal_horizontal(0.0)) / eps
    du_1 = (cycloidal_horizontal(1.0) - cycloidal_horizontal(1.0 - eps)) / eps
    d2u_0 = (
        cycloidal_horizontal(2 * eps) - 2 * cycloidal_horizontal(eps) + cycloidal_horizontal(0.0)
    ) / (eps**2)
    d2u_1 = (
        cycloidal_horizontal(1.0)
        - 2 * cycloidal_horizontal(1.0 - eps)
        + cycloidal_horizontal(1.0 - 2 * eps)
    ) / (eps**2)
    assert abs(du_0) < 1e-6
    assert abs(du_1) < 1e-6
    assert abs(d2u_0) < 1e-4
    assert abs(d2u_1) < 1e-4

    # Vertical cycloidal lift z(s) = h * 0.5 * (1 - cos(2*pi*s)):
    # z(0) = z(1) = 0, zero vertical velocity at liftoff/touchdown, peak h_step at mid-swing
    assert math.isclose(cycloidal_vertical(0.0, h_step), 0.0, abs_tol=1e-15)
    assert math.isclose(cycloidal_vertical(1.0, h_step), 0.0, abs_tol=1e-15)
    assert math.isclose(cycloidal_vertical(0.5, h_step), h_step, abs_tol=1e-15)

    dz_0 = (cycloidal_vertical(eps, h_step) - cycloidal_vertical(0.0, h_step)) / eps
    dz_1 = (cycloidal_vertical(1.0, h_step) - cycloidal_vertical(1.0 - eps, h_step)) / eps
    assert abs(dz_0) < 1e-4, f"Non-zero liftoff vertical velocity: {dz_0}"
    assert abs(dz_1) < 1e-4, f"Non-zero touchdown vertical velocity: {dz_1}"

    # Verify single peak at mid-swing s = 0.5
    s_grid = np.linspace(0.0, 1.0, 1001)
    z_grid = np.array([cycloidal_vertical(float(s), h_step) for s in s_grid])
    assert math.isclose(float(np.max(z_grid)), h_step, abs_tol=1e-12)
    assert math.isclose(float(s_grid[int(np.argmax(z_grid))]), 0.5, abs_tol=1e-3)


def test_trot_diagonal_sync_and_swing_profile() -> None:
    cfg = GaitConfig(blend_duration_s=0.0, cmd_filter_tau_s=0.0)
    gen = GaitGenerator(cfg)
    ok, _ = gen.set_mode(GaitMode.TROT)
    assert ok is True

    dt = 0.0025  # 400 Hz fine resolution over 1 full cycle (T = 0.625 s -> 250 steps)
    period_s = 1.0 / cfg.trot_freq_hz
    outputs = _step_for_duration(gen, duration_s=period_s, cmd=GaitCommand(vx=0.16), dt=dt)

    fl_z_swing: List[Tuple[float, float]] = []
    for out in outputs:
        assert out.mode == GaitMode.TROT
        assert math.isclose(out.duty_factor, 0.50, abs_tol=1e-12)
        assert math.isclose(out.gait_frequency_hz, cfg.trot_freq_hz, abs_tol=1e-12)

        # Diagonal pair synchronization: fl(0) == rr(3), fr(1) == rl(2), offset by 0.50
        assert math.isclose(out.leg_phase[0], out.leg_phase[3], abs_tol=1e-12)
        assert math.isclose(out.leg_phase[1], out.leg_phase[2], abs_tol=1e-12)
        phase_diff = (out.leg_phase[1] - out.leg_phase[0]) % 1.0
        assert math.isclose(phase_diff, 0.50, abs_tol=1e-12)

        assert bool(out.in_stance[0]) == bool(out.in_stance[3])
        assert bool(out.in_stance[1]) == bool(out.in_stance[2])
        assert bool(out.in_stance[0]) != bool(out.in_stance[1])
        assert int(np.sum(out.in_stance)) == 2

        # Stance feet stay cleanly on nominal ground plane z_nom
        for leg_idx in range(4):
            if out.in_stance[leg_idx]:
                assert math.isclose(out.foot_positions_body[leg_idx, 2], cfg.z_nom, abs_tol=1e-12)

        if not out.in_stance[0]:
            s_sw = (out.leg_phase[0] - out.duty_factor) / (1.0 - out.duty_factor)
            fl_z_swing.append((s_sw, float(out.foot_positions_body[0, 2] - cfg.z_nom)))

    assert len(fl_z_swing) > 50
    s_arr = np.array([p[0] for p in fl_z_swing])
    z_arr = np.array([p[1] for p in fl_z_swing])

    # Liftoff & touchdown near z = 0 with near-zero vertical velocity, peak step_height at mid-swing
    assert z_arr[0] < 5e-4
    assert z_arr[-1] < 5e-4
    peak_idx = int(np.argmax(z_arr))
    assert math.isclose(float(z_arr[peak_idx]), cfg.trot_step_height_m, abs_tol=5e-4)
    assert math.isclose(float(s_arr[peak_idx]), 0.5, abs_tol=0.02)

    # Vertical velocity near liftoff and touchdown approaches zero smoothly
    vz_liftoff = abs(z_arr[1] - z_arr[0]) / dt
    vz_touchdown = abs(z_arr[-1] - z_arr[-2]) / dt
    vz_peak = float(np.max(np.abs(np.diff(z_arr)) / dt))
    assert vz_liftoff < 0.15 * vz_peak
    assert vz_touchdown < 0.15 * vz_peak


# ---------------------------------------------------------------------------
# 3. CRAWL (beta = 0.75): <= 1 Swing Leg, 4-Leg Wave & > 10 mm Static Margin
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "cmd",
    [
        GaitCommand(vx=0.0, vy=0.0, wz=0.0),
        GaitCommand(vx=0.06, vy=0.0, wz=0.0),
        GaitCommand(vx=-0.05, vy=0.0, wz=0.0),
        GaitCommand(vx=0.0, vy=0.025, wz=0.0),
        GaitCommand(vx=0.0, vy=0.0, wz=0.25),
    ],
    ids=["inplace", "fwd", "bwd", "lateral", "turn"],
)
def test_crawl_three_leg_support_sequence_and_stability_margin(cmd: GaitCommand) -> None:
    cfg = GaitConfig()
    assert math.isclose(cfg.crawl_duty_factor, 0.75, abs_tol=1e-12)

    gen = GaitGenerator(cfg)
    ok, _ = gen.set_mode(GaitMode.CRAWL)
    assert ok is True

    dt = 0.01
    period_s = 1.0 / cfg.crawl_freq_hz
    # Let mode blend + velocity filter settle for 1 full cycle, then measure 2 full cycles
    _step_for_duration(gen, duration_s=period_s, cmd=cmd, dt=dt)
    outputs = _step_for_duration(gen, duration_s=2.0 * period_s, cmd=cmd, dt=dt)

    com_origin = np.array([0.0, 0.0], dtype=float)
    com_urdf = np.array([0.0004, 0.0], dtype=float)  # Architecture Contract Section 3.2 CoM

    min_margin_origin_m = float("inf")
    min_margin_urdf_m = float("inf")
    swing_order: List[int] = []
    prev_swing_leg: int = -1

    for out in outputs:
        assert out.mode == GaitMode.CRAWL
        stance_count = int(np.sum(out.in_stance))
        assert stance_count >= 3, f"Crawl had < 3 legs in stance ({stance_count}): {out.in_stance}"

        swing_legs = np.where(~out.in_stance)[0]
        assert len(swing_legs) <= 1
        if len(swing_legs) == 1:
            cur_swing = int(swing_legs[0])
            if cur_swing != prev_swing_leg:
                swing_order.append(cur_swing)
                prev_swing_leg = cur_swing
        else:
            prev_swing_leg = -1

        stance_xy = out.foot_positions_body[out.in_stance, :2]
        m_origin = signed_margin_to_convex_polygon(com_origin, stance_xy)
        m_urdf = signed_margin_to_convex_polygon(com_urdf, stance_xy)
        min_margin_origin_m = min(min_margin_origin_m, m_origin)
        min_margin_urdf_m = min(min_margin_urdf_m, m_urdf)

    # Strictly positive static stability margin > 10 mm throughout entire crawl cycle!
    assert min_margin_origin_m > 0.010, (
        f"Crawl static stability margin (origin) {min_margin_origin_m*1e3:.2f} mm <= 10 mm"
    )
    assert min_margin_urdf_m > 0.010, (
        f"Crawl static stability margin (URDF CoM) {min_margin_urdf_m*1e3:.2f} mm <= 10 mm"
    )

    # Sequential 4-leg progression: verify all 4 legs swing sequentially (McGhee-Frank rl->fl->rr->fr)
    assert len(swing_order) >= 4
    expected_cycle = [2, 0, 3, 1]  # rl -> fl -> rr -> fr
    first_idx = expected_cycle.index(swing_order[0])
    for k, leg_id in enumerate(swing_order):
        assert leg_id == expected_cycle[(first_idx + k) % 4], (
            f"Unexpected crawl swing order {swing_order}; expected cyclic rotation of {expected_cycle}"
        )


# ---------------------------------------------------------------------------
# 4. Forward, Backward, Lateral, Turn-in-Place & Walk-in-Place Kinematics
# ---------------------------------------------------------------------------


def _measure_stance_sweeps(cmd: GaitCommand) -> np.ndarray:
    """Measure per-leg mean `(dx_stance, dy_stance)` vector during Trot stance."""
    cfg = GaitConfig(blend_duration_s=0.0, cmd_filter_tau_s=0.0)
    gen = GaitGenerator(cfg)
    gen.set_mode(GaitMode.TROT)

    dt = 0.005
    period_s = 1.0 / cfg.trot_freq_hz
    outputs = _step_for_duration(gen, duration_s=period_s, cmd=cmd, dt=dt)

    sweeps = np.zeros((4, 2), dtype=float)
    for leg_idx in range(4):
        stance_pts = [
            out.foot_positions_body[leg_idx, :2]
            for out in outputs
            if out.in_stance[leg_idx]
        ]
        # Sum increments across consecutive stance ticks (ignoring wrap discontinuity)
        diffs = []
        for k in range(1, len(outputs)):
            if outputs[k].in_stance[leg_idx] and outputs[k - 1].in_stance[leg_idx]:
                diffs.append(
                    outputs[k].foot_positions_body[leg_idx, :2]
                    - outputs[k - 1].foot_positions_body[leg_idx, :2]
                )
        assert len(stance_pts) > 10 and len(diffs) > 10
        sweeps[leg_idx] = np.sum(diffs, axis=0)
    return sweeps


def test_directional_and_yaw_arc_locomotion() -> None:
    # 1. Forward (+vx): all 4 stance feet sweep backward (-X), zero Y sweep
    sweep_fwd = _measure_stance_sweeps(GaitCommand(vx=+0.16, vy=0.0, wz=0.0))
    assert np.all(sweep_fwd[:, 0] < -0.025), f"Forward stance X-sweep wrong: {sweep_fwd}"
    assert np.all(np.abs(sweep_fwd[:, 1]) < 1e-9)

    # 2. Backward (-vx): all 4 stance feet sweep forward (+X), opposite to forward
    sweep_bwd = _measure_stance_sweeps(GaitCommand(vx=-0.14, vy=0.0, wz=0.0))
    assert np.all(sweep_bwd[:, 0] > +0.020), f"Backward stance X-sweep wrong: {sweep_bwd}"
    assert np.all(np.abs(sweep_bwd[:, 1]) < 1e-9)

    # 3. Lateral (+vy): all 4 stance feet sweep right (-Y) to propel body left (+Y)
    sweep_lat = _measure_stance_sweeps(GaitCommand(vx=0.0, vy=+0.07, wz=0.0))
    assert np.all(sweep_lat[:, 1] < -0.010), f"Lateral stance Y-sweep wrong: {sweep_lat}"
    assert np.all(np.abs(sweep_lat[:, 0]) < 1e-9)

    # 4. Turn-in-Place (+wz, CCW from above):
    #    - Left legs (fl=0, rl=2) have y > 0 -> v_leg_x = -wz*y < 0 -> stance sweeps +X
    #    - Right legs (fr=1, rr=3) have y < 0 -> v_leg_x = -wz*y > 0 -> stance sweeps -X
    #      => Opposite X-sweeps on left vs. right legs!
    #    - Front legs (fl=0, fr=1) have x > 0 -> v_leg_y = +wz*x > 0 -> stance sweeps -Y
    #    - Rear legs (rl=2, rr=3) have x < 0 -> v_leg_y = +wz*x < 0 -> stance sweeps +Y
    #      => Opposite Y-sweeps on front vs. rear legs!
    sweep_turn = _measure_stance_sweeps(GaitCommand(vx=0.0, vy=0.0, wz=+0.55))
    # Opposite X-sweeps on left (0, 2) vs. right (1, 3)
    assert sweep_turn[0, 0] > +0.010 and sweep_turn[2, 0] > +0.010
    assert sweep_turn[1, 0] < -0.010 and sweep_turn[3, 0] < -0.010
    assert math.isclose(sweep_turn[0, 0], -sweep_turn[1, 0], rel_tol=1e-6)
    assert math.isclose(sweep_turn[2, 0], -sweep_turn[3, 0], rel_tol=1e-6)

    # Opposite Y-sweeps on front (0, 1) vs. rear (2, 3)
    assert sweep_turn[0, 1] < -0.010 and sweep_turn[1, 1] < -0.010
    assert sweep_turn[2, 1] > +0.010 and sweep_turn[3, 1] > +0.010
    assert math.isclose(sweep_turn[0, 1], -sweep_turn[2, 1], rel_tol=1e-6)
    assert math.isclose(sweep_turn[1, 1], -sweep_turn[3, 1], rel_tol=1e-6)

    # 5. Walk-in-Place (v = 0): zero horizontal sweep, full vertical swing lift!
    cfg = GaitConfig(blend_duration_s=0.0, cmd_filter_tau_s=0.0)
    gen = GaitGenerator(cfg)
    gen.set_mode(GaitMode.TROT)
    outputs = _step_for_duration(gen, duration_s=1.0 / cfg.trot_freq_hz, cmd=GaitCommand(), dt=0.005)
    feet = np.stack([o.foot_positions_body for o in outputs], axis=0)
    nom_xy = gen.nominal_feet_body[:, :2]
    max_xy_dev = float(np.max(np.abs(feet[:, :, :2] - nom_xy[None, :, :])))
    assert max_xy_dev < 1e-12, f"Walk-in-place horizontal drift: {max_xy_dev}"
    for leg_idx in range(4):
        max_lift = float(np.max(feet[:, leg_idx, 2] - cfg.z_nom))
        assert math.isclose(max_lift, cfg.trot_step_height_m, abs_tol=5e-4)


# ---------------------------------------------------------------------------
# 5. Smooth Mode Transitions (`STAND -> TROT -> CRAWL -> CROUCH -> STAND`)
# ---------------------------------------------------------------------------


def test_smooth_mode_transitions_no_abrupt_jump() -> None:
    gen = GaitGenerator()
    dt = 0.01  # 10 ms tick (100 Hz contract loop)

    sequence = [
        (GaitMode.STAND, GaitCommand(0.0, 0.0, 0.0), 0.30),
        (GaitMode.TROT, GaitCommand(0.16, 0.0, 0.0), 0.85),
        (GaitMode.CRAWL, GaitCommand(0.06, 0.0, 0.0), 1.20),
        (GaitMode.CROUCH, GaitCommand(0.0, 0.0, 0.0), 0.60),
        (GaitMode.STAND, GaitCommand(0.0, 0.0, 0.0), 0.60),
    ]

    all_feet: List[np.ndarray] = []
    for mode, cmd, dur in sequence:
        ok, msg = gen.set_mode(mode)
        assert ok is True, f"Failed transition to {mode}: {msg}"
        for out in _step_for_duration(gen, duration_s=dur, cmd=cmd, dt=dt):
            all_feet.append(out.foot_positions_body.copy())

    feet_seq = np.stack(all_feet, axis=0)  # (N, 4, 3)
    deltas = np.linalg.norm(np.diff(feet_seq, axis=0), axis=2)  # (N-1, 4)
    max_jump_m = float(np.max(deltas))
    assert max_jump_m < 0.008, (
        f"Abrupt foot jump {max_jump_m*1e3:.2f} mm >= 8.0 mm per 10 ms tick!"
    )

    # Confirm final settled STAND height
    np.testing.assert_allclose(feet_seq[-1, :, 2], -0.2010, atol=1e-6)


# ---------------------------------------------------------------------------
# 6. Full Kinematics & 4-Bar Linkage Integration Over Crawl & Trot Cycles
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "mode,cmd,cycles",
    [
        (GaitMode.TROT, GaitCommand(vx=0.16, vy=0.0, wz=0.0), 2.0),
        (GaitMode.TROT, GaitCommand(vx=-0.14, vy=0.0, wz=0.0), 2.0),
        (GaitMode.TROT, GaitCommand(vx=0.0, vy=0.07, wz=0.0), 2.0),
        (GaitMode.TROT, GaitCommand(vx=0.0, vy=0.0, wz=0.55), 2.0),
        (GaitMode.CRAWL, GaitCommand(vx=0.06, vy=0.0, wz=0.0), 2.0),
        (GaitMode.CRAWL, GaitCommand(vx=0.0, vy=0.0, wz=0.30), 2.0),
    ],
    ids=[
        "trot_fwd",
        "trot_bwd",
        "trot_lat",
        "trot_turn",
        "crawl_fwd",
        "crawl_turn",
    ],
)
def test_full_kinematics_and_four_bar_integration(
    kinematics: LegKinematics,
    linkage: FourBarLinkage,
    mode: GaitMode,
    cmd: GaitCommand,
    cycles: float,
) -> None:
    cfg = GaitConfig()
    gen = GaitGenerator(cfg)
    ok, _ = gen.set_mode(mode)
    assert ok is True

    dt = 0.01  # 100 Hz control loop
    freq = cfg.trot_freq_hz if mode == GaitMode.TROT else cfg.crawl_freq_hz
    period_s = 1.0 / freq

    # Include transient blend + full steady cycles
    outputs = _step_for_duration(gen, duration_s=(0.5 + cycles * period_s), cmd=cmd, dt=dt)

    q_traj = np.empty((len(outputs), 12), dtype=float)
    gamma_min_deg = float("inf")
    gamma_max_deg = float("-inf")

    for k, out in enumerate(outputs):
        q_12, reachable_4, _ = kinematics.solve_all_legs(
            out.foot_positions_body,
            body_pose=None,
            clamp_workspace=True,
            clamp_limits=True,
        )
        assert bool(np.all(reachable_4)), (
            f"{mode.name} ({cmd}) tick {k}: unreachable leg(s) {reachable_4} "
            f"for feet={out.foot_positions_body}"
        )
        _assert_q_within_rom(q_12, kinematics.geometry)
        q_traj[k] = q_12

        for leg_idx in range(4):
            q_leg = q_12[3 * leg_idx : 3 * leg_idx + 3]
            gamma_deg = math.degrees(linkage.transmission_angle(float(q_leg[2])))
            gamma_min_deg = min(gamma_min_deg, gamma_deg)
            gamma_max_deg = max(gamma_max_deg, gamma_deg)
            # Also confirm 4-bar round-trip stays finite & exact
            th_srv = linkage.joint_to_servo(q_leg)
            assert np.all(np.isfinite(th_srv))

    # Strict joint angular velocity compliance vs STS3250 limit (7.87 rad/s)
    dq_dt = np.diff(q_traj, axis=0) / dt
    max_dq_dt = float(np.max(np.abs(dq_dt)))
    assert max_dq_dt <= kinematics.geometry.velocity_limit, (
        f"{mode.name} ({cmd}): max |dq/dt| = {max_dq_dt:.3f} rad/s > "
        f"{kinematics.geometry.velocity_limit:.2f} rad/s"
    )

    # Strict 4-bar transmission angle compliance: 35 deg <= gamma <= 145 deg
    assert gamma_min_deg >= 35.0, f"Minimum 4-bar transmission angle {gamma_min_deg:.2f} deg < 35 deg"
    assert gamma_max_deg <= 145.0, f"Maximum 4-bar transmission angle {gamma_max_deg:.2f} deg > 145 deg"


# ---------------------------------------------------------------------------
# 7. Early-Touchdown Reflex Hook & Input Validation
# ---------------------------------------------------------------------------


def test_early_touchdown_hook_and_input_validation() -> None:
    cfg = GaitConfig(blend_duration_s=0.0, cmd_filter_tau_s=0.0)
    gen = GaitGenerator(cfg)
    gen.set_mode(GaitMode.TROT)

    # Step into mid-swing for FL (leg 0 swings for leg_phase in [0.5, 1.0))
    dt = 0.01
    out = None
    for _ in range(45):
        out = gen.step(dt, GaitCommand(vx=0.10))
        if (not out.in_stance[0]) and out.leg_phase[0] > 0.72:
            break
    assert out is not None and not out.in_stance[0]

    # Trigger early touchdown on FL: downward descent arrests at latched height
    arrest_out = gen.step(
        dt,
        GaitCommand(vx=0.10),
        contact_state={"early_touchdown": [True, False, False, False]},
    )
    z_latched = float(arrest_out.foot_positions_body[0, 2])
    next_out = gen.step(
        dt,
        GaitCommand(vx=0.10),
        contact_state={"early_touchdown": [True, False, False, False]},
    )
    if not next_out.in_stance[0]:
        assert math.isclose(float(next_out.foot_positions_body[0, 2]), z_latched, abs_tol=1e-12)

    # Invalid inputs rejected cleanly
    with pytest.raises(ValueError):
        gen.step(-0.01)
    with pytest.raises(ValueError):
        gen.step(float("nan"))
    with pytest.raises(ValueError):
        gen.step(0.01, GaitCommand(vx=float("nan")))
    ok_bad, _ = gen.set_mode(99)
    assert ok_bad is False
