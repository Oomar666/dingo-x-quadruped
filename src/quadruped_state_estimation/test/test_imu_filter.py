"""Unit tests for quadruped_state_estimation.imu_filter (Phase 8).

Verifies:
  1. Exact REP-103 +roll (+12 deg) and +pitch (+15 deg) signs from static gravity vectors.
  2. Coupled roll+pitch+yaw Euler-rate kinematic integration vs. naive integration over a
     2.0 s dynamic maneuver (error < 0.2 deg).
  3. 3g linear-acceleration spike rejection (accel_gated == True, tilt error < 0.5 deg).
  4. Online gyro-bias convergence from constant [+0.02, -0.015, +0.01] rad/s bias while
     stationary (recovers within 15%, roll/pitch error < 0.3 deg).
  5. calibrate_from_buffer, NaN/Inf input rejection, and rpy_to_quaternion /
     quaternion_to_rpy round-trip (< 1e-12).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

# Allow running pytest directly from source tree before `colcon build`
_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from quadruped_state_estimation.imu_filter import (  # noqa: E402
    ImuAttitudeFilter,
    ImuFilterConfig,
    gravity_body_vector,
    quaternion_to_rpy,
    rpy_to_quaternion,
    wrap_angle,
)


def _euler_rates_to_body_omega(
    roll: float,
    pitch: float,
    d_roll: float,
    d_pitch: float,
    d_yaw: float,
) -> np.ndarray:
    """Inverse REP-103 ZYX Euler-rate kinematics: (d_roll, d_pitch, d_yaw) -> (p, q, r)."""
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    p = d_roll - d_yaw * sp
    q = d_pitch * cr + d_yaw * sr * cp
    r = -d_pitch * sr + d_yaw * cr * cp
    return np.array([p, q, r], dtype=np.float64)


def test_rep103_static_gravity_roll_and_pitch_signs() -> None:
    """Verify exact REP-103 +roll (+12 deg) and +pitch (+15 deg) from static gravity."""
    g = 9.81
    zero_gyro = np.zeros(3, dtype=np.float64)

    # Case 1: +12 deg roll (right side dips -> +Y tilts up -> ay > 0, az > 0)
    roll_true = math.radians(+12.0)
    accel_roll = np.array([0.0, g * math.sin(roll_true), g * math.cos(roll_true)])
    filt_roll = ImuAttitudeFilter(ImuFilterConfig(gravity_mps2=g))
    est_roll = filt_roll.update(accel_roll, zero_gyro, dt=0.005)
    assert est_roll.valid
    assert not est_roll.accel_gated
    assert math.degrees(est_roll.roll) == pytest.approx(+12.0, abs=1e-6)
    assert math.degrees(est_roll.pitch) == pytest.approx(0.0, abs=1e-6)

    # Case 2: +15 deg pitch (nose pitches down -> +X tilts down -> ax < 0, az > 0)
    pitch_true = math.radians(+15.0)
    accel_pitch = np.array([-g * math.sin(pitch_true), 0.0, g * math.cos(pitch_true)])
    filt_pitch = ImuAttitudeFilter(ImuFilterConfig(gravity_mps2=g))
    est_pitch = filt_pitch.update(accel_pitch, zero_gyro, dt=0.005)
    assert est_pitch.valid
    assert not est_pitch.accel_gated
    assert math.degrees(est_pitch.roll) == pytest.approx(0.0, abs=1e-6)
    assert math.degrees(est_pitch.pitch) == pytest.approx(+15.0, abs=1e-6)

    # Case 3: Combined (+12 deg roll, +15 deg pitch) static gravity vector
    accel_both = gravity_body_vector(roll_true, pitch_true, gravity_mps2=g)
    filt_both = ImuAttitudeFilter(ImuFilterConfig(gravity_mps2=g))
    est_both = filt_both.update(accel_both, zero_gyro, dt=0.005)
    assert est_both.valid
    assert math.degrees(est_both.roll) == pytest.approx(+12.0, abs=1e-6)
    assert math.degrees(est_both.pitch) == pytest.approx(+15.0, abs=1e-6)
    assert np.allclose(est_both.linear_acceleration, 0.0, atol=1e-9)


def test_coupled_euler_rate_kinematics_vs_naive_integration() -> None:
    """Verify coupled Euler-rate kinematics beats naive integration (< 0.2 deg over 2 s)."""
    dt = 0.005  # 200 Hz
    steps = 400  # 2.0 s
    g = 9.81

    # Pure gyro integration (alpha = 1.0 after init) isolates kinematic integration accuracy
    filt = ImuAttitudeFilter(
        ImuFilterConfig(alpha=1.0, bias_learning_rate=0.0, gravity_mps2=g)
    )

    def _gt_state(t: float):
        w_r = 2.0 * math.pi * 0.40
        w_p = 2.0 * math.pi * 0.35
        w_y = 2.0 * math.pi * 0.30
        a_r = math.radians(25.0)
        a_p = math.radians(22.0)
        a_y = math.radians(40.0)
        r = a_r * math.sin(w_r * t)
        p = a_p * math.cos(w_p * t)
        y = a_y * math.sin(w_y * t)
        dr = a_r * w_r * math.cos(w_r * t)
        dp = -a_p * w_p * math.sin(w_p * t)
        dy = a_y * w_y * math.cos(w_y * t)
        return r, p, y, dr, dp, dy

    r0, p0, y0, _, _, _ = _gt_state(0.0)
    # Initialize filter at t = 0
    filt.update(gravity_body_vector(r0, p0, g), np.zeros(3), dt=0.0)
    roll_naive = r0
    pitch_naive = p0

    max_err_coupled_deg = 0.0
    max_err_naive_deg = 0.0

    for k in range(steps):
        # Evaluate body omega at midpoint for accurate ground-truth excitation
        t_mid = (k + 0.5) * dt
        r_m, p_m, _, dr_m, dp_m, dy_m = _gt_state(t_mid)
        omega = _euler_rates_to_body_omega(r_m, p_m, dr_m, dp_m, dy_m)

        t_next = (k + 1) * dt
        r_gt, p_gt, _, _, _, _ = _gt_state(t_next)
        accel = gravity_body_vector(r_gt, p_gt, g)

        est = filt.update(accel, omega, dt=dt)
        roll_naive += float(omega[0]) * dt
        pitch_naive += float(omega[1]) * dt

        err_c = max(
            abs(math.degrees(wrap_angle(est.roll - r_gt))),
            abs(math.degrees(wrap_angle(est.pitch - p_gt))),
        )
        err_n = max(
            abs(math.degrees(wrap_angle(roll_naive - r_gt))),
            abs(math.degrees(wrap_angle(pitch_naive - p_gt))),
        )
        max_err_coupled_deg = max(max_err_coupled_deg, err_c)
        max_err_naive_deg = max(max_err_naive_deg, err_n)

    assert max_err_coupled_deg < 0.2, f"Coupled Euler error {max_err_coupled_deg:.3f} deg >= 0.2 deg"
    assert max_err_naive_deg > 2.0, (
        f"Expected naive integration to drift significantly (> 2.0 deg), got {max_err_naive_deg:.3f} deg"
    )
    assert max_err_coupled_deg < 0.1 * max_err_naive_deg


def test_3g_linear_acceleration_spike_rejection() -> None:
    """Verify 3g lateral/longitudinal spike triggers accel_gated and keeps tilt error < 0.5 deg."""
    dt = 0.005
    g = 9.81
    filt = ImuAttitudeFilter(ImuFilterConfig(alpha=0.98, gravity_mps2=g))

    roll_true = math.radians(5.0)
    pitch_true = math.radians(-4.0)
    g_vec = gravity_body_vector(roll_true, pitch_true, g)
    zero_gyro = np.zeros(3, dtype=np.float64)

    # Settle for 0.2 s at static pose
    for _ in range(40):
        est = filt.update(g_vec, zero_gyro, dt=dt)
        assert not est.accel_gated

    # Inject a 3g lateral + longitudinal linear acceleration spike for 0.5 s (100 samples)
    spike_vec = np.array([2.2 * g, -2.0 * g, 0.5 * g], dtype=np.float64)
    accel_spike = g_vec + spike_vec
    assert np.linalg.norm(accel_spike) / g > 2.8

    max_err_deg = 0.0
    for _ in range(100):
        est = filt.update(accel_spike, zero_gyro, dt=dt)
        assert est.valid
        assert est.accel_gated is True
        err_r = abs(math.degrees(wrap_angle(est.roll - roll_true)))
        err_p = abs(math.degrees(wrap_angle(est.pitch - pitch_true)))
        max_err_deg = max(max_err_deg, err_r, err_p)

    assert max_err_deg < 0.5, f"Tilt error during 3g spike reached {max_err_deg:.3f} deg (>= 0.5 deg)"


def test_online_gyro_bias_convergence_stationary() -> None:
    """Inject constant [+0.02, -0.015, +0.01] rad/s bias while stationary and verify convergence."""
    dt = 0.005  # 200 Hz
    g = 9.81
    true_bias = np.array([+0.02, -0.015, +0.01], dtype=np.float64)
    filt = ImuAttitudeFilter(
        ImuFilterConfig(alpha=0.98, bias_learning_rate=0.002, gravity_mps2=g)
    )

    roll_true = math.radians(2.0)
    pitch_true = math.radians(-3.0)
    accel_static = gravity_body_vector(roll_true, pitch_true, g)

    # Run 6.0 s stationary (1200 steps @ 200 Hz -> (1 - 0.002)^1200 ~= 0.09 < 0.15)
    max_tilt_err_deg = 0.0
    for _ in range(1200):
        est = filt.update(accel_static, true_bias, dt=dt)
        assert est.valid
        assert est.stationary is True
        err_r = abs(math.degrees(wrap_angle(est.roll - roll_true)))
        err_p = abs(math.degrees(wrap_angle(est.pitch - pitch_true)))
        max_tilt_err_deg = max(max_tilt_err_deg, err_r, err_p)

    rel_err = np.abs(filt.gyro_bias - true_bias) / np.abs(true_bias)
    assert np.all(rel_err < 0.15), (
        f"Gyro bias failed to converge within 15%: est={filt.gyro_bias}, true={true_bias}, rel={rel_err}"
    )
    assert max_tilt_err_deg < 0.3, (
        f"Roll/pitch error exceeded 0.3 deg during bias convergence: {max_tilt_err_deg:.3f} deg"
    )


def test_calibrate_from_buffer_nan_rejection_and_quat_roundtrip() -> None:
    """Verify calibrate_from_buffer, NaN/Inf rejection, and RPY <-> Quaternion round-trip (< 1e-12)."""
    g = 9.81
    filt = ImuAttitudeFilter(ImuFilterConfig(gravity_mps2=g))

    # 1. calibrate_from_buffer with slight mount tilt + gyro bias + one NaN row ignored
    bias_true = np.array([0.012, -0.008, 0.005], dtype=np.float64)
    tilt_r, tilt_p = math.radians(1.5), math.radians(-2.0)
    accel_mount = gravity_body_vector(tilt_r, tilt_p, g)

    gyro_buf = np.vstack([np.tile(bias_true, (200, 1)), [[float("nan"), 0.0, 0.0]]])
    accel_buf = np.vstack([np.tile(accel_mount, (200, 1)), [[0.0, float("inf"), g]]])

    cal = filt.calibrate_from_buffer(gyro_buf, accel_buf, zero_level_trim=True)
    assert cal["num_gyro_samples"] == 200
    assert cal["num_accel_samples"] == 200
    assert np.allclose(cal["gyro_bias"], bias_true, atol=1e-12)
    assert cal["roll_trim"] == pytest.approx(tilt_r, abs=1e-9)
    assert cal["pitch_trim"] == pytest.approx(tilt_p, abs=1e-9)

    est_zero = filt.update(accel_mount, bias_true, dt=0.005)
    assert est_zero.valid
    assert abs(est_zero.roll) < 1e-9
    assert abs(est_zero.pitch) < 1e-9

    # 2. NaN / Inf / negative dt rejection must return valid=False and preserve state
    prev_roll, prev_pitch, prev_yaw = est_zero.roll, est_zero.pitch, est_zero.yaw
    bad_inputs = [
        ([float("nan"), 0.0, g], [0.0, 0.0, 0.0], 0.005),
        ([0.0, float("inf"), g], [0.0, 0.0, 0.0], 0.005),
        ([0.0, 0.0, g], [0.0, float("-inf"), 0.0], 0.005),
        ([0.0, 0.0, g], [0.0, 0.0, 0.0], float("nan")),
        ([0.0, 0.0, g], [0.0, 0.0, 0.0], -0.01),
    ]
    for a_bad, g_bad, dt_bad in bad_inputs:
        bad_est = filt.update(a_bad, g_bad, dt=dt_bad)
        assert bad_est.valid is False
        assert bad_est.roll == pytest.approx(prev_roll, abs=1e-15)
        assert bad_est.pitch == pytest.approx(prev_pitch, abs=1e-15)
        assert bad_est.yaw == pytest.approx(prev_yaw, abs=1e-15)
        assert np.all(np.isfinite(bad_est.quaternion))

    # 3. rpy_to_quaternion / quaternion_to_rpy round-trip (< 1e-12) across 200 poses
    rng = np.random.default_rng(42)
    for _ in range(200):
        r = float(rng.uniform(-math.pi + 1e-3, math.pi - 1e-3))
        p = float(rng.uniform(-math.radians(85.0), math.radians(85.0)))
        y = float(rng.uniform(-math.pi + 1e-3, math.pi - 1e-3))
        q = rpy_to_quaternion(r, p, y)
        assert math.isclose(float(np.linalg.norm(q)), 1.0, abs_tol=1e-14)
        r2, p2, y2 = quaternion_to_rpy(q)
        assert abs(wrap_angle(r2 - r)) < 1e-12
        assert abs(p2 - p) < 1e-12
        assert abs(wrap_angle(y2 - y)) < 1e-12
