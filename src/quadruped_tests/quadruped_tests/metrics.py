"""Pure NumPy/Python quantitative benchmarking KPI engine for Dingo-X Phase 11.

Zero ROS or Gazebo dependencies so metrics can be computed identically inside
unit tests, offline CSV/bag analysis, and live benchmark runners.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Optional, Sequence

import numpy as np


def _to_1d_float(values: Sequence[float] | np.ndarray, name: str) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64).reshape(-1)
    if arr.size == 0:
        raise ValueError(f"{name} must be non-empty.")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} contains non-finite values (NaN/Inf).")
    return arr


def _validate_same_length(name_a: str, a: np.ndarray, name_b: str, b: np.ndarray) -> None:
    if a.shape[0] != b.shape[0]:
        raise ValueError(
            f"{name_a} and {name_b} must have the same length, got {a.shape[0]} vs {b.shape[0]}."
        )


def compute_attitude_metrics(
    t_s: Sequence[float] | np.ndarray,
    roll_deg: Sequence[float] | np.ndarray,
    pitch_deg: Sequence[float] | np.ndarray,
    t_start_s: Optional[float] = None,
    t_end_s: Optional[float] = None,
) -> Dict[str, float]:
    """Compute roll/pitch attitude error statistics in degrees.

    Parameters
    ----------
    t_s : array_like, shape (N,)
        Timestamps in seconds.
    roll_deg : array_like, shape (N,)
        Body roll angle in degrees.
    pitch_deg : array_like, shape (N,)
        Body pitch angle in degrees.
    t_start_s, t_end_s : float, optional
        Optional inclusive time window `[t_start_s, t_end_s]` to slice before scoring.

    Returns
    -------
    dict
        Keys: ``roll_rmse_deg``, ``pitch_rmse_deg``, ``max_abs_roll_deg``,
        ``max_abs_pitch_deg``, ``mean_roll_deg``, ``mean_pitch_deg``, ``num_samples``.
    """
    t = _to_1d_float(t_s, "t_s")
    roll = _to_1d_float(roll_deg, "roll_deg")
    pitch = _to_1d_float(pitch_deg, "pitch_deg")
    _validate_same_length("t_s", t, "roll_deg", roll)
    _validate_same_length("t_s", t, "pitch_deg", pitch)

    mask = np.ones(t.shape[0], dtype=bool)
    if t_start_s is not None:
        mask &= t >= float(t_start_s)
    if t_end_s is not None:
        mask &= t <= float(t_end_s)

    if not np.any(mask):
        raise ValueError("No samples remain after applying [t_start_s, t_end_s] window.")

    r_win = roll[mask]
    p_win = pitch[mask]

    return {
        "roll_rmse_deg": float(np.sqrt(np.mean(r_win * r_win))),
        "pitch_rmse_deg": float(np.sqrt(np.mean(p_win * p_win))),
        "max_abs_roll_deg": float(np.max(np.abs(r_win))),
        "max_abs_pitch_deg": float(np.max(np.abs(p_win))),
        "mean_roll_deg": float(np.mean(r_win)),
        "mean_pitch_deg": float(np.mean(p_win)),
        "num_samples": int(r_win.size),
    }


def compute_settling_time(
    t_s: Sequence[float] | np.ndarray,
    signal_deg: Sequence[float] | np.ndarray,
    t_impulse_s: float,
    band_deg: float = 2.0,
    hold_s: float = 0.4,
) -> Dict[str, Any]:
    """Compute peak deflection, time to peak, and settling time back inside `±band_deg`.

    A signal is considered settled at timestamp ``t_settle >= t_peak`` if ``|signal_deg| <= band_deg``
    holds continuously for at least ``hold_s`` seconds starting at ``t_settle`` (and the trace
    covers at least ``t_settle + hold_s``).

    Parameters
    ----------
    t_s : array_like, shape (N,)
        Monotonically non-decreasing timestamps in seconds.
    signal_deg : array_like, shape (N,)
        Attitude signal in degrees.
    t_impulse_s : float
        Timestamp of the disturbance onset (s).
    band_deg : float, default=2.0
        Symmetric settling band half-width in degrees (`±band_deg`).
    hold_s : float, default=0.4
        Required continuous dwell duration inside `±band_deg` (s).

    Returns
    -------
    dict
        Keys: ``peak_deflection_deg``, ``signed_peak_deg``, ``time_to_peak_s``,
        ``settling_time_s`` (float or None), ``t_settle_s`` (float or None),
        ``settled`` (bool), ``band_deg``, ``hold_s``.
    """
    t = _to_1d_float(t_s, "t_s")
    sig = _to_1d_float(signal_deg, "signal_deg")
    _validate_same_length("t_s", t, "signal_deg", sig)

    if not math.isfinite(t_impulse_s):
        raise ValueError(f"t_impulse_s must be finite, got {t_impulse_s!r}")
    if not math.isfinite(band_deg) or band_deg < 0.0:
        raise ValueError(f"band_deg must be finite and >= 0, got {band_deg!r}")
    if not math.isfinite(hold_s) or hold_s < 0.0:
        raise ValueError(f"hold_s must be finite and >= 0, got {hold_s!r}")

    post_mask = t >= float(t_impulse_s)
    if not np.any(post_mask):
        raise ValueError(
            f"No samples at or after t_impulse_s={t_impulse_s} (max t_s={float(t[-1])})."
        )

    t_post = t[post_mask]
    s_post = sig[post_mask]
    abs_post = np.abs(s_post)

    peak_idx = int(np.argmax(abs_post))
    peak_deflection_deg = float(abs_post[peak_idx])
    signed_peak_deg = float(s_post[peak_idx])
    time_to_peak_s = float(t_post[peak_idx] - float(t_impulse_s))

    settling_time_s: Optional[float] = None
    t_settle_s: Optional[float] = None
    settled = False

    n_post = t_post.size
    t_end = float(t_post[-1])

    for i in range(peak_idx, n_post):
        if abs_post[i] > band_deg:
            continue
        t_candidate = float(t_post[i])
        if hold_s <= 0.0:
            t_settle_s = t_candidate
            settling_time_s = float(t_candidate - float(t_impulse_s))
            settled = True
            break
        if t_end + 1e-9 < t_candidate + hold_s:
            # Remaining trace is shorter than hold_s; cannot verify continuous hold.
            break
        # Check all samples in [t_candidate, t_candidate + hold_s]
        end_idx = int(np.searchsorted(t_post, t_candidate + hold_s, side="right"))
        if np.all(abs_post[i:end_idx] <= band_deg):
            t_settle_s = t_candidate
            settling_time_s = float(t_candidate - float(t_impulse_s))
            settled = True
            break

    return {
        "peak_deflection_deg": peak_deflection_deg,
        "signed_peak_deg": signed_peak_deg,
        "time_to_peak_s": time_to_peak_s,
        "settling_time_s": settling_time_s,
        "t_settle_s": t_settle_s,
        "settled": settled,
        "band_deg": float(band_deg),
        "hold_s": float(hold_s),
    }


def compute_joint_tracking_metrics(
    cmd_hist: Sequence[Sequence[float]] | np.ndarray,
    meas_hist: Sequence[Sequence[float]] | np.ndarray,
) -> Dict[str, Any]:
    """Compute 12-DOF joint tracking RMSE (`rad` and `deg`) and max absolute error.

    Parameters
    ----------
    cmd_hist : array_like, shape (N, D) or (D,)
        Commanded joint angles in radians (typically `D=12`).
    meas_hist : array_like, shape (N, D) or (D,)
        Measured joint angles in radians.

    Returns
    -------
    dict
        Keys: ``rmse_rad``, ``rmse_deg``, ``max_abs_err_rad``, ``max_abs_err_deg``,
        ``per_joint_rmse_rad``, ``per_joint_rmse_deg``, ``per_joint_max_abs_err_rad``.
    """
    cmd = np.asarray(cmd_hist, dtype=np.float64)
    meas = np.asarray(meas_hist, dtype=np.float64)
    if cmd.ndim == 1:
        cmd = cmd[np.newaxis, :]
    if meas.ndim == 1:
        meas = meas[np.newaxis, :]
    if cmd.shape != meas.shape or cmd.ndim != 2 or cmd.shape[0] == 0 or cmd.shape[1] == 0:
        raise ValueError(
            f"cmd_hist and meas_hist must have matching non-empty 2D shape (N, D), "
            f"got {cmd.shape} vs {meas.shape}."
        )
    if not (np.all(np.isfinite(cmd)) and np.all(np.isfinite(meas))):
        raise ValueError("cmd_hist or meas_hist contains non-finite values.")

    err = cmd - meas
    abs_err = np.abs(err)

    rmse_rad = float(np.sqrt(np.mean(err * err)))
    max_abs_err_rad = float(np.max(abs_err))
    per_joint_rmse_rad = np.sqrt(np.mean(err * err, axis=0))
    per_joint_max_rad = np.max(abs_err, axis=0)

    rad2deg = 180.0 / math.pi
    return {
        "rmse_rad": rmse_rad,
        "rmse_deg": float(rmse_rad * rad2deg),
        "max_abs_err_rad": max_abs_err_rad,
        "max_abs_err_deg": float(max_abs_err_rad * rad2deg),
        "per_joint_rmse_rad": [float(x) for x in per_joint_rmse_rad],
        "per_joint_rmse_deg": [float(x * rad2deg) for x in per_joint_rmse_rad],
        "per_joint_max_abs_err_rad": [float(x) for x in per_joint_max_rad],
    }


def compute_foot_placement_metrics(
    target_hist: Sequence[Any] | np.ndarray,
    actual_fk_hist: Sequence[Any] | np.ndarray,
) -> Dict[str, Any]:
    """Compute 3D foot placement RMSE and Z-height error in millimeters.

    Parameters
    ----------
    target_hist : array_like, shape (N, 4, 3), (4, 3), or (N, 3)
        Desired foot positions in meters.
    actual_fk_hist : array_like, same shape as ``target_hist``
        Achieved FK foot positions in meters.

    Returns
    -------
    dict
        Keys: ``rmse_3d_mm``, ``mean_3d_err_mm``, ``max_3d_err_mm``,
        ``z_rmse_mm``, ``z_max_abs_err_mm``, ``per_leg_rmse_3d_mm``.
    """
    tgt = np.asarray(target_hist, dtype=np.float64)
    act = np.asarray(actual_fk_hist, dtype=np.float64)
    if tgt.shape != act.shape or tgt.size == 0 or tgt.shape[-1] != 3:
        raise ValueError(
            f"target_hist and actual_fk_hist must have matching non-empty shape (..., 3), "
            f"got {tgt.shape} vs {act.shape}."
        )
    if not (np.all(np.isfinite(tgt)) and np.all(np.isfinite(act))):
        raise ValueError("target_hist or actual_fk_hist contains non-finite values.")

    diff = tgt - act
    sq_dist = np.sum(diff * diff, axis=-1)
    dist_m = np.sqrt(sq_dist)
    z_err_m = diff[..., 2]

    per_leg_rmse_3d_mm: Optional[list[float]] = None
    if tgt.ndim == 3 and tgt.shape[1] == 4:
        per_leg_rmse_3d_mm = [
            float(np.sqrt(np.mean(sq_dist[:, i])) * 1000.0) for i in range(4)
        ]

    return {
        "rmse_3d_mm": float(np.sqrt(np.mean(sq_dist)) * 1000.0),
        "mean_3d_err_mm": float(np.mean(dist_m) * 1000.0),
        "max_3d_err_mm": float(np.max(dist_m) * 1000.0),
        "z_rmse_mm": float(np.sqrt(np.mean(z_err_m * z_err_m)) * 1000.0),
        "z_max_abs_err_mm": float(np.max(np.abs(z_err_m)) * 1000.0),
        "per_leg_rmse_3d_mm": per_leg_rmse_3d_mm,
    }


def compute_locomotion_metrics(
    t_s: Sequence[float] | np.ndarray,
    x_m: Sequence[float] | np.ndarray,
    y_m: Sequence[float] | np.ndarray,
    z_m: Sequence[float] | np.ndarray,
) -> Dict[str, float]:
    """Compute planar displacement, mean speed, and body height statistics.

    Parameters
    ----------
    t_s, x_m, y_m, z_m : array_like, shape (N,)
        Timestamps (s) and world-frame base_link coordinates (m).

    Returns
    -------
    dict
        Keys: ``dx_m``, ``dy_m``, ``displacement_m``, ``path_length_m``,
        ``duration_s``, ``mean_speed_mps``, ``mean_vx_mps``, ``min_z_m``,
        ``mean_z_m``, ``max_z_m``.
    """
    t = _to_1d_float(t_s, "t_s")
    x = _to_1d_float(x_m, "x_m")
    y = _to_1d_float(y_m, "y_m")
    z = _to_1d_float(z_m, "z_m")
    _validate_same_length("t_s", t, "x_m", x)
    _validate_same_length("t_s", t, "y_m", y)
    _validate_same_length("t_s", t, "z_m", z)

    dx_m = float(x[-1] - x[0])
    dy_m = float(y[-1] - y[0])
    displacement_m = float(math.hypot(dx_m, dy_m))
    duration_s = float(t[-1] - t[0])

    if x.size >= 2:
        step_dx = np.diff(x)
        step_dy = np.diff(y)
        path_length_m = float(np.sum(np.hypot(step_dx, step_dy)))
    else:
        path_length_m = 0.0

    if duration_s > 1e-12:
        mean_speed_mps = float(displacement_m / duration_s)
        mean_vx_mps = float(dx_m / duration_s)
    else:
        mean_speed_mps = 0.0
        mean_vx_mps = 0.0

    return {
        "dx_m": dx_m,
        "dy_m": dy_m,
        "displacement_m": displacement_m,
        "path_length_m": path_length_m,
        "duration_s": duration_s,
        "mean_speed_mps": mean_speed_mps,
        "mean_vx_mps": mean_vx_mps,
        "min_z_m": float(np.min(z)),
        "mean_z_m": float(np.mean(z)),
        "max_z_m": float(np.max(z)),
    }


def compute_effort_proxy(
    vel_hist: Sequence[Sequence[float]] | np.ndarray,
    cmd_err_hist: Sequence[Sequence[float]] | np.ndarray,
    kp_eff: float = 100.0,
) -> Dict[str, Any]:
    """Compute kinematic/PD actuator effort and mechanical power proxies.

    Clearly labeled as a kinematic/PD effort proxy (not measured motor torque
    telemetry) for simulation setups where effort telemetry is zero.

    Parameters
    ----------
    vel_hist : array_like, shape (N, D) or (D,)
        Measured joint angular velocities in rad/s.
    cmd_err_hist : array_like, shape (N, D) or (D,)
        Joint position tracking error `(q_cmd - q_meas)` in rad.
    kp_eff : float, default=100.0
        Effective proportional stiffness gain (N·m/rad) used for proxy torque.

    Returns
    -------
    dict
        Keys: ``rms_velocity_rads``, ``max_abs_velocity_rads``,
        ``rms_tracking_error_rad``, ``effort_index_nm``,
        ``mechanical_power_proxy_w``, ``kp_eff``, ``is_proxy``, ``note``.
    """
    vel = np.asarray(vel_hist, dtype=np.float64)
    err = np.asarray(cmd_err_hist, dtype=np.float64)
    if vel.ndim == 1:
        vel = vel[np.newaxis, :]
    if err.ndim == 1:
        err = err[np.newaxis, :]
    if vel.shape != err.shape or vel.ndim != 2 or vel.shape[0] == 0 or vel.shape[1] == 0:
        raise ValueError(
            f"vel_hist and cmd_err_hist must have matching non-empty 2D shape (N, D), "
            f"got {vel.shape} vs {err.shape}."
        )
    if not (np.all(np.isfinite(vel)) and np.all(np.isfinite(err))):
        raise ValueError("vel_hist or cmd_err_hist contains non-finite values.")
    if not math.isfinite(kp_eff) or kp_eff < 0.0:
        raise ValueError(f"kp_eff must be finite and >= 0, got {kp_eff!r}")

    rms_vel = float(np.sqrt(np.mean(vel * vel)))
    max_abs_vel = float(np.max(np.abs(vel)))
    rms_err = float(np.sqrt(np.mean(err * err)))
    tau_proxy = kp_eff * err
    effort_index_nm = float(np.sqrt(np.mean(tau_proxy * tau_proxy)))
    # Total instantaneous mechanical power proxy summed across joints, averaged over time
    power_proxy_w = float(np.mean(np.sum(np.abs(tau_proxy * vel), axis=1)))

    return {
        "rms_velocity_rads": rms_vel,
        "max_abs_velocity_rads": max_abs_vel,
        "rms_tracking_error_rad": rms_err,
        "effort_index_nm": effort_index_nm,
        "mechanical_power_proxy_w": power_proxy_w,
        "kp_eff": float(kp_eff),
        "is_proxy": True,
        "note": (
            "Kinematic/PD effort proxy derived from joint velocity and position tracking "
            "error (used when direct actuator torque telemetry is unavailable)."
        ),
    }


def compute_reduction_pct(off_val: float, on_val: float) -> float:
    """Compute exact percentage reduction `(off_val - on_val) / off_val * 100.0`.

    Positive values indicate a reduction (improvement) when enabled.
    """
    off_f = float(off_val)
    on_f = float(on_val)
    if not (math.isfinite(off_f) and math.isfinite(on_f)):
        raise ValueError(f"off_val and on_val must be finite, got {off_val!r}, {on_val!r}")
    if abs(off_f) <= 1e-12:
        return 0.0 if abs(on_f) <= 1e-12 else float("nan")
    return float((off_f - on_f) / off_f * 100.0)
