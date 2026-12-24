"""Unit tests for quadruped_balance_controller (PID + Support Polygon).

Verifies:
  1. First-order unity-gain kinematic slope plant (theta_world = theta_slope + u_act,
     tau_act = 25 ms, dt = 10 ms):
       - 12 deg (-0.2094 rad) uphill ramp step: |theta_world| < 0.3 deg within 2.0 s,
         zero overshoot > 2.5 deg, steady u_cmd ~= +12 deg.
       - 10 deg (+0.1745 rad) lateral cross-slope step: |roll_world| < 0.3 deg within 2.0 s.
       - Conditional anti-windup recovery: saturates on 20 deg (0.349 rad) slope for 3.0 s,
         drops to 0 deg -> recovers to |theta_world| < 0.5 deg in < 1.2 s.
       - Gyro-rate D-term damping without derivative kick on step setpoint change.
       - Smooth disable/re-enable transition (max |du| < 0.05 rad/tick) & NaN/Inf rejection.
  2. Support polygon geometry (`compute_support_polygon`):
       - 4-foot rectangle, 3-foot triangle (inside vs. outside CoM), 2-foot trot line
         (negative margin off-line), 1-foot, 0-foot, and tilted gravity-projection shift.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

# Allow running pytest directly from workspace root without colcon install.
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from quadruped_balance_controller import (  # noqa: E402
    AxisPidConfig,
    BalanceController,
    BalancePidConfig,
    DecoupledAxisPid,
    compute_support_polygon,
)

# Nominal Dingo-X foot positions in base_link frame (ARCHITECTURE_CONTRACT.md Section 2.2)
NOMINAL_FEET = [
    (+0.11165, +0.1130, -0.2010),  # fl
    (+0.11165, -0.1130, -0.2010),  # fr
    (-0.11165, +0.1130, -0.2010),  # rl
    (-0.11165, -0.1130, -0.2010),  # rr
]


def _simulate_slope_axis(
    axis: str,
    slope_fn,
    duration_s: float,
    dt: float = 0.01,
    tau_act: float = 0.025,
    controller: BalanceController | None = None,
):
    """Simulate unity-gain kinematic slope plant: theta_world = theta_slope + u_act."""
    ctrl = controller if controller is not None else BalanceController()
    n_steps = int(round(duration_s / dt))
    alpha_act = 1.0 - math.exp(-dt / tau_act)

    u_act = 0.0
    prev_theta = slope_fn(0.0)
    times, thetas, cmds, sats = [], [], [], []

    for k in range(n_steps):
        t = k * dt
        theta_slope = slope_fn(t)
        theta_world = theta_slope + u_act
        rate = (theta_world - prev_theta) / dt if k > 0 else 0.0
        prev_theta = theta_world

        if axis == "pitch":
            out = ctrl.update(
                roll_meas=0.0,
                pitch_meas=theta_world,
                dt=dt,
                roll_rate=0.0,
                pitch_rate=rate,
            )
            u_cmd = out.pitch_cmd
            sat = out.saturated_pitch
        else:
            out = ctrl.update(
                roll_meas=theta_world,
                pitch_meas=0.0,
                dt=dt,
                roll_rate=rate,
                pitch_rate=0.0,
            )
            u_cmd = out.roll_cmd
            sat = out.saturated_roll

        u_act += alpha_act * (u_cmd - u_act)
        times.append(t)
        thetas.append(theta_world)
        cmds.append(u_cmd)
        sats.append(sat)

    return np.asarray(times), np.asarray(thetas), np.asarray(cmds), np.asarray(sats)


# =============================================================================
# 1. Closed-Loop Kinematic Slope Plant & PID Tests
# =============================================================================


def test_ramp_12deg_step_response() -> None:
    """12 deg uphill ramp (-0.2094 rad): |theta_world| < 0.3 deg by 2.0 s, overshoot < 2.5 deg."""
    slope_rad = -math.radians(12.0)  # -0.20944 rad (nose pitched up)
    times, thetas, cmds, _ = _simulate_slope_axis(
        axis="pitch",
        slope_fn=lambda _t: slope_rad,
        duration_s=2.5,
        dt=0.01,
        tau_act=0.025,
    )

    idx_2s = int(np.searchsorted(times, 2.0))
    theta_at_2s_deg = abs(math.degrees(thetas[idx_2s]))
    # Overshoot past 0 deg (positive pitch when correcting negative slope)
    overshoot_deg = float(np.max(np.degrees(thetas)))
    steady_cmd_deg = math.degrees(float(np.mean(cmds[idx_2s:])))

    assert theta_at_2s_deg < 0.3, f"Expected |theta_world(2.0s)| < 0.3 deg, got {theta_at_2s_deg:.3f} deg"
    assert overshoot_deg < 2.5, f"Expected overshoot < 2.5 deg, got {overshoot_deg:.3f} deg"
    assert abs(steady_cmd_deg - 12.0) < 0.3, f"Expected steady u_cmd ~= +12 deg, got {steady_cmd_deg:.3f} deg"


def test_cross_slope_10deg_step_response() -> None:
    """10 deg lateral cross-slope (+0.1745 rad): |roll_world| < 0.3 deg within 2.0 s."""
    slope_rad = math.radians(10.0)  # +0.17453 rad
    times, rolls, cmds, _ = _simulate_slope_axis(
        axis="roll",
        slope_fn=lambda _t: slope_rad,
        duration_s=2.5,
        dt=0.01,
        tau_act=0.025,
    )

    idx_2s = int(np.searchsorted(times, 2.0))
    roll_at_2s_deg = abs(math.degrees(rolls[idx_2s]))
    steady_cmd_deg = math.degrees(float(np.mean(cmds[idx_2s:])))

    assert roll_at_2s_deg < 0.3, f"Expected |roll_world(2.0s)| < 0.3 deg, got {roll_at_2s_deg:.3f} deg"
    assert abs(steady_cmd_deg - (-10.0)) < 0.3, f"Expected steady u_cmd ~= -10 deg, got {steady_cmd_deg:.3f} deg"


def test_conditional_anti_windup_recovery() -> None:
    """Saturate on 20 deg (0.349 rad > 14.9 deg max) for 3.0 s, drop to 0 deg -> recover < 1.2 s."""
    slope_sat = math.radians(20.0)  # 0.34907 rad > max_corr_rad = 0.26 rad (14.9 deg)
    t_drop = 3.0

    ctrl = BalanceController()
    times, rolls, cmds, sats = _simulate_slope_axis(
        axis="roll",
        slope_fn=lambda t: slope_sat if t < t_drop else 0.0,
        duration_s=5.5,
        dt=0.01,
        tau_act=0.025,
        controller=ctrl,
    )

    idx_drop = int(np.searchsorted(times, t_drop))
    # Verify saturation occurred during the 20 deg hold and integrator respected clamp
    assert bool(np.any(sats[:idx_drop])), "Expected controller to saturate on 20 deg slope"
    assert abs(ctrl.roll_pid.integral_term) <= ctrl.config.roll.anti_windup_limit + 1e-9

    # Verify zero windup deadband lag: exits saturation within 0.15 s and recovers < 2.0 deg in < 1.2 s
    post_t = times[idx_drop:] - t_drop
    post_deg = np.abs(np.degrees(rolls[idx_drop:]))
    post_sats = sats[idx_drop:]
    unsat_idx = np.where(~post_sats)[0]
    assert unsat_idx.size > 0 and float(post_t[unsat_idx[0]]) < 0.15, "Windup lag detected exiting saturation"

    outside_2deg = np.where(post_deg >= 2.0)[0]
    recovery_2deg_s = float(post_t[outside_2deg[-1]]) if outside_2deg.size > 0 else 0.0
    assert recovery_2deg_s < 1.2, f"Anti-windup recovery too slow: {recovery_2deg_s:.3f} s (req < 1.2 s)"
    assert float(post_deg[-1]) < 0.3, f"Expected steady recovery < 0.3 deg, got {post_deg[-1]:.3f} deg"


def test_gyro_rate_d_term_damping_without_derivative_kick() -> None:
    """Direct gyro-rate D-term damps body rate and causes zero kick on step setpoint change."""
    cfg = AxisPidConfig(
        kp=0.40,
        ki=2.20,
        kd=0.05,
        deriv_lpf_hz=0.0,  # Disable LPF to test exact analytical D-term response
        max_corr_rad=0.26,
        anti_windup_limit=0.26,
        max_slew_rate_rads=0.0,  # Disable slew clamp to inspect raw PID kick
    )
    dt = 0.01

    # (a) Step setpoint change (desired: 0 -> +0.10 rad) with zero body angular rate
    pid_gyro = DecoupledAxisPid(cfg)
    pid_gyro.update(desired=0.0, measured=0.0, dt=dt, measured_rate=0.0)
    u_step_gyro = pid_gyro.update(desired=0.10, measured=0.0, dt=dt, measured_rate=0.0)
    expected_no_kick = cfg.kp * 0.10 + cfg.ki * 0.10 * dt
    assert math.isclose(u_step_gyro, expected_no_kick, rel_tol=1e-9, abs_tol=1e-9)

    # Compare against error-derivative mode (measured_rate=None) which DOES kick
    pid_err_d = DecoupledAxisPid(cfg)
    pid_err_d.update(desired=0.0, measured=0.0, dt=dt, measured_rate=None)
    u_step_err = pid_err_d.update(desired=0.10, measured=0.0, dt=dt, measured_rate=None)
    assert u_step_err > u_step_gyro + 0.10, "Expected error-derivative mode to exhibit setpoint kick"

    # (b) Positive measured angular rate (+1.0 rad/s) produces negative damping contribution
    pid_damp = DecoupledAxisPid(cfg)
    u_damp = pid_damp.update(desired=0.0, measured=0.0, dt=dt, measured_rate=+1.0)
    assert math.isclose(u_damp, -cfg.kd * 1.0, rel_tol=1e-9, abs_tol=1e-9)


def test_smooth_disable_reenable_and_nan_rejection() -> None:
    """Disable/re-enable transitions satisfy max |du| < 0.05 rad/tick and NaN inputs are rejected."""
    dt = 0.01
    ctrl = BalanceController(BalancePidConfig(transition_tau_s=0.15), enabled=True)

    # Converge on a 10 deg roll slope first
    prev_roll_cmd = 0.0
    for _ in range(150):
        out = ctrl.update(roll_meas=math.radians(10.0), pitch_meas=0.0, dt=dt, roll_rate=0.0, pitch_rate=0.0)
        prev_roll_cmd = out.roll_cmd
    assert abs(prev_roll_cmd) > 0.10

    # Disable stabilization and check smooth fade to 0.0
    ctrl.set_enabled(False)
    max_delta_disable = 0.0
    for _ in range(40):
        out = ctrl.update(roll_meas=math.radians(10.0), pitch_meas=0.0, dt=dt, roll_rate=0.0, pitch_rate=0.0)
        max_delta_disable = max(max_delta_disable, abs(out.roll_cmd - prev_roll_cmd))
        prev_roll_cmd = out.roll_cmd

    assert max_delta_disable < 0.05, f"Disable jump too large: {max_delta_disable:.4f} rad/tick"
    assert abs(prev_roll_cmd) < 1e-9, "Expected command to reach 0.0 after disable fade"

    # Re-enable stabilization and check smooth ramp-in
    ctrl.set_enabled(True)
    max_delta_enable = 0.0
    for _ in range(40):
        out = ctrl.update(roll_meas=math.radians(10.0), pitch_meas=0.0, dt=dt, roll_rate=0.0, pitch_rate=0.0)
        max_delta_enable = max(max_delta_enable, abs(out.roll_cmd - prev_roll_cmd))
        prev_roll_cmd = out.roll_cmd

    assert max_delta_enable < 0.05, f"Re-enable jump too large: {max_delta_enable:.4f} rad/tick"

    # NaN / Inf / non-positive dt rejection: output must remain finite and unchanged
    valid_last = prev_roll_cmd
    for bad_args in [
        dict(roll_meas=math.nan, pitch_meas=0.0, dt=dt),
        dict(roll_meas=0.0, pitch_meas=math.inf, dt=dt),
        dict(roll_meas=0.0, pitch_meas=0.0, dt=dt, roll_rate=math.nan),
        dict(roll_meas=0.0, pitch_meas=0.0, dt=0.0),
        dict(roll_meas=0.0, pitch_meas=0.0, dt=-0.01),
    ]:
        out_bad = ctrl.update(**bad_args)
        assert math.isfinite(out_bad.roll_cmd) and math.isfinite(out_bad.pitch_cmd)
        assert math.isclose(out_bad.roll_cmd, valid_last, abs_tol=1e-12)


# =============================================================================
# 2. Support Polygon & Gravity-Projection Stability Margin Tests
# =============================================================================


def test_support_polygon_4_foot_rectangle() -> None:
    """4-foot nominal stand forms a 4-vertex CCW rectangle with positive margin = 0.11165 m."""
    res = compute_support_polygon(NOMINAL_FEET, [True, True, True, True], roll_rad=0.0, pitch_rad=0.0)
    assert res.stance_count == 4
    assert res.hull_xy.shape == (4, 2)
    assert res.is_statically_stable is True
    assert math.isclose(res.z_plane, -0.2010, abs_tol=1e-9)
    assert math.isclose(res.stability_margin_m, 0.11165, abs_tol=1e-5)


def test_support_polygon_3_foot_triangle_inside_vs_outside() -> None:
    """3-foot crawl stance: positive margin when CoM inside triangle, negative when outside."""
    # Lift front-right foot (fr=False); remaining triangle: fl, rl, rr
    in_stance = [True, False, True, True]

    res_in = compute_support_polygon(NOMINAL_FEET, in_stance, com_body=(-0.03, +0.03, 0.0))
    assert res_in.stance_count == 3
    assert res_in.hull_xy.shape == (3, 2)
    assert res_in.is_statically_stable is True
    assert res_in.stability_margin_m > 0.02

    res_out = compute_support_polygon(NOMINAL_FEET, in_stance, com_body=(+0.06, -0.06, 0.0))
    assert res_out.stance_count == 3
    assert res_out.is_statically_stable is False
    assert res_out.stability_margin_m < -0.04


def test_support_polygon_2_foot_trot_line() -> None:
    """2-foot diagonal trot line has zero area: statically unstable and negative margin off-line."""
    # Diagonal Pair A: fl + rr
    in_stance = [True, False, False, True]

    res_on_line = compute_support_polygon(NOMINAL_FEET, in_stance, com_body=(0.0, 0.0, 0.0))
    assert res_on_line.stance_count == 2
    assert res_on_line.hull_xy.shape == (2, 2)
    assert res_on_line.is_statically_stable is False
    assert math.isclose(res_on_line.stability_margin_m, 0.0, abs_tol=1e-9)

    res_off_line = compute_support_polygon(NOMINAL_FEET, in_stance, com_body=(+0.05, -0.05, 0.0))
    assert res_off_line.is_statically_stable is False
    assert res_off_line.stability_margin_m < -0.05


def test_support_polygon_1_foot_and_0_foot() -> None:
    """Degenerate 1-foot and 0-foot stances return negative margins and unstable status."""
    res_1 = compute_support_polygon(NOMINAL_FEET, [True, False, False, False])
    assert res_1.stance_count == 1
    assert res_1.hull_xy.shape == (1, 2)
    assert res_1.is_statically_stable is False
    expected_d = math.hypot(0.11165, 0.1130)
    assert math.isclose(res_1.stability_margin_m, -expected_d, abs_tol=1e-6)

    res_0 = compute_support_polygon(NOMINAL_FEET, [False, False, False, False])
    assert res_0.stance_count == 0
    assert res_0.hull_xy.shape == (0, 2)
    assert res_0.is_statically_stable is False
    assert res_0.stability_margin_m == -1.0


def test_support_polygon_tilted_gravity_projection_shift() -> None:
    """REP-103 tilt shifts projected CoM: +pitch -> +X (nose), +roll -> -Y (right side)."""
    # +15 deg pitch (nose dips down): gravity projection onto z=-0.201 shifts +X by H*tan(15 deg)
    pitch = math.radians(15.0)
    res_p = compute_support_polygon(NOMINAL_FEET, [True, True, True, True], pitch_rad=pitch)
    expected_dx = 0.2010 * math.tan(pitch)
    assert math.isclose(res_p.com_proj_xy[0], expected_dx, abs_tol=1e-6)
    assert math.isclose(res_p.com_proj_xy[1], 0.0, abs_tol=1e-6)
    assert math.isclose(res_p.stability_margin_m, 0.11165 - expected_dx, abs_tol=1e-5)

    # +15 deg roll (right side dips down): gravity projection shifts -Y by H*tan(15 deg)
    roll = math.radians(15.0)
    res_r = compute_support_polygon(NOMINAL_FEET, [True, True, True, True], roll_rad=roll)
    expected_dy = -0.2010 * math.tan(roll)
    assert math.isclose(res_r.com_proj_xy[0], 0.0, abs_tol=1e-6)
    assert math.isclose(res_r.com_proj_xy[1], expected_dy, abs_tol=1e-6)
    assert math.isclose(res_r.stability_margin_m, 0.1130 - abs(expected_dy), abs_tol=1e-5)
