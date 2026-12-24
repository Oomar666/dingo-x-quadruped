"""Pure NumPy/math acceleration-gated complementary IMU attitude filter.

Implements ROS REP-103 coordinate conventions for the Dingo-X 12-DOF quadruped:
  * +X Forward, +Y Left, +Z Up
  * +Roll about +X (right side dips)
  * +Pitch about +Y (nose pitches down)
  * +Yaw about +Z (counter-clockwise from above)

Zero ROS dependencies so the filter can be unit-tested standalone and reused
across simulation and embedded hardware deployments.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Sequence, Tuple

import numpy as np


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle in radians to the half-open interval (-pi, pi]."""
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return float(wrapped)


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert REP-103 ZYX Euler angles (roll, pitch, yaw) to [qx, qy, qz, qw]."""
    hr = 0.5 * float(roll)
    hp = 0.5 * float(pitch)
    hy = 0.5 * float(yaw)

    cr, sr = math.cos(hr), math.sin(hr)
    cp, sp = math.cos(hp), math.sin(hp)
    cy, sy = math.cos(hy), math.sin(hy)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy

    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    norm = float(np.linalg.norm(q))
    if norm > 0.0:
        q /= norm
    else:
        q[:] = (0.0, 0.0, 0.0, 1.0)
    return q


def quaternion_to_rpy(quaternion_xyzw: Sequence[float]) -> Tuple[float, float, float]:
    """Convert a quaternion [qx, qy, qz, qw] to REP-103 (roll, pitch, yaw) in rad."""
    q = np.asarray(quaternion_xyzw, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm <= 0.0:
        return (0.0, 0.0, 0.0)
    qx, qy, qz, qw = q / norm

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (float(roll), float(pitch), float(yaw))


def gravity_body_vector(roll: float, pitch: float, gravity_mps2: float = 9.81) -> np.ndarray:
    """Compute R(roll, pitch)^T @ [0, 0, g]^T (specific force of gravity in body frame)."""
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    return np.array(
        [
            -gravity_mps2 * sp,
            gravity_mps2 * sr * cp,
            gravity_mps2 * cr * cp,
        ],
        dtype=np.float64,
    )


def accel_to_roll_pitch(accel_xyz: np.ndarray) -> Tuple[float, float]:
    """Compute REP-103 (roll, pitch) in radians from body specific-force vector."""
    ax, ay, az = float(accel_xyz[0]), float(accel_xyz[1]), float(accel_xyz[2])
    roll_acc = math.atan2(ay, az)
    pitch_acc = math.atan2(-ax, math.hypot(ay, az))
    return (roll_acc, pitch_acc)


@dataclass(frozen=True)
class ImuFilterConfig:
    """Configuration for the acceleration-gated complementary IMU attitude filter."""

    alpha: float = 0.996
    accel_gate_min_g: float = 0.92
    accel_gate_max_g: float = 1.08
    max_accel_fusion_gyro_rads: float = 0.80
    bias_learning_rate: float = 0.002
    stationary_gyro_thresh_rads: float = 0.05
    stationary_accel_tol_g: float = 0.03
    gyro_lpf_hz: float = 35.0
    gravity_mps2: float = 9.81
    gimbal_lock_pitch_deg: float = 85.0
    smooth_gate_taper: bool = True
    max_dt_s: float = 0.5

    def __post_init__(self) -> None:
        if not (0.0 <= self.alpha <= 1.0):
            raise ValueError(f"alpha must be in [0, 1], got {self.alpha}")
        if not (0.0 < self.accel_gate_min_g < self.accel_gate_max_g):
            raise ValueError(
                "accel_gate_min_g must be positive and strictly less than accel_gate_max_g"
            )
        if not (0.0 <= self.bias_learning_rate <= 1.0):
            raise ValueError(
                f"bias_learning_rate must be in [0, 1], got {self.bias_learning_rate}"
            )
        if self.gravity_mps2 <= 0.0:
            raise ValueError(f"gravity_mps2 must be positive, got {self.gravity_mps2}")
        if not (0.0 < self.gimbal_lock_pitch_deg < 90.0):
            raise ValueError(
                f"gimbal_lock_pitch_deg must be in (0, 90), got {self.gimbal_lock_pitch_deg}"
            )
        if self.max_dt_s <= 0.0:
            raise ValueError(f"max_dt_s must be positive, got {self.max_dt_s}")


@dataclass(frozen=True)
class ImuEstimate:
    """Filtered IMU attitude, body rates, linear acceleration, and diagnostics."""

    roll: float
    pitch: float
    yaw: float
    quaternion: np.ndarray
    angular_velocity: np.ndarray
    linear_acceleration: np.ndarray
    gyro_bias: np.ndarray
    accel_norm_g: float
    accel_gated: bool
    stationary: bool
    valid: bool


class ImuAttitudeFilter:
    """REP-103 acceleration-gated complementary attitude filter with gyro-bias tracking."""

    def __init__(self, config: Optional[ImuFilterConfig] = None) -> None:
        self._config = config if config is not None else ImuFilterConfig()
        self._max_pitch_rad = math.radians(self._config.gimbal_lock_pitch_deg)

        self._roll: float = 0.0
        self._pitch: float = 0.0
        self._yaw: float = 0.0
        self._gyro_bias: np.ndarray = np.zeros(3, dtype=np.float64)
        self._gyro_lpf: np.ndarray = np.zeros(3, dtype=np.float64)
        self._roll_trim: float = 0.0
        self._pitch_trim: float = 0.0
        self._initialized: bool = False
        self._lpf_initialized: bool = False
        self._last_estimate: ImuEstimate = self._build_estimate(
            linear_accel=np.zeros(3, dtype=np.float64),
            accel_norm_g=1.0,
            accel_gated=False,
            stationary=False,
            valid=False,
        )

    @property
    def config(self) -> ImuFilterConfig:
        """Return immutable filter configuration."""
        return self._config

    @property
    def initialized(self) -> bool:
        """Return True once attitude has been initialized from a valid accel sample."""
        return self._initialized

    @property
    def gyro_bias(self) -> np.ndarray:
        """Return a copy of the current 3-axis gyro bias estimate (rad/s)."""
        return self._gyro_bias.copy()

    @property
    def roll_trim(self) -> float:
        """Return the calibrated roll level trim (rad)."""
        return self._roll_trim

    @property
    def pitch_trim(self) -> float:
        """Return the calibrated pitch level trim (rad)."""
        return self._pitch_trim

    @property
    def last_estimate(self) -> ImuEstimate:
        """Return the most recent ImuEstimate."""
        return self._last_estimate

    def reset(self, keep_calibration: bool = True) -> None:
        """Reset filter state, optionally preserving gyro bias and level trim."""
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._gyro_lpf = np.zeros(3, dtype=np.float64)
        self._initialized = False
        self._lpf_initialized = False
        if not keep_calibration:
            self._gyro_bias = np.zeros(3, dtype=np.float64)
            self._roll_trim = 0.0
            self._pitch_trim = 0.0
        self._last_estimate = self._build_estimate(
            linear_accel=np.zeros(3, dtype=np.float64),
            accel_norm_g=1.0,
            accel_gated=False,
            stationary=False,
            valid=False,
        )

    def calibrate_from_buffer(
        self,
        gyro_samples: Sequence[Sequence[float]],
        accel_samples: Optional[Sequence[Sequence[float]]] = None,
        zero_level_trim: bool = True,
    ) -> Dict[str, object]:
        """Estimate static gyro bias and optional roll/pitch level trim from buffers.

        Args:
            gyro_samples: Sequence of (wx, wy, wz) rad/s samples captured while stationary.
            accel_samples: Optional sequence of (ax, ay, az) m/s^2 samples captured while
                stationary. When provided and ``zero_level_trim`` is True, sets roll/pitch
                trim so the calibrated pose reads (0, 0).
            zero_level_trim: Whether to compute and apply roll/pitch level trim from
                ``accel_samples``.

        Returns:
            Dictionary with keys ``gyro_bias``, ``roll_trim``, ``pitch_trim``,
            ``num_gyro_samples``, and ``num_accel_samples``.
        """
        gyro_arr = np.asarray(gyro_samples, dtype=np.float64)
        if gyro_arr.ndim != 2 or gyro_arr.shape[1] != 3:
            raise ValueError("gyro_samples must have shape (N, 3)")
        valid_gyro_mask = np.all(np.isfinite(gyro_arr), axis=1)
        valid_gyro = gyro_arr[valid_gyro_mask]
        if valid_gyro.shape[0] == 0:
            raise ValueError("gyro_samples contains no finite samples")

        self._gyro_bias = np.mean(valid_gyro, axis=0)
        self._gyro_lpf = np.zeros(3, dtype=np.float64)
        self._lpf_initialized = False

        num_accel = 0
        if accel_samples is not None:
            accel_arr = np.asarray(accel_samples, dtype=np.float64)
            if accel_arr.ndim != 2 or accel_arr.shape[1] != 3:
                raise ValueError("accel_samples must have shape (M, 3)")
            valid_accel_mask = np.all(np.isfinite(accel_arr), axis=1)
            valid_accel = accel_arr[valid_accel_mask]
            num_accel = int(valid_accel.shape[0])
            if num_accel > 0:
                mean_accel = np.mean(valid_accel, axis=0)
                if float(np.linalg.norm(mean_accel)) > 1e-6:
                    raw_roll, raw_pitch = accel_to_roll_pitch(mean_accel)
                    if zero_level_trim:
                        self._roll_trim = raw_roll
                        self._pitch_trim = max(
                            -self._max_pitch_rad, min(self._max_pitch_rad, raw_pitch)
                        )
                        self._roll = 0.0
                        self._pitch = 0.0
                    else:
                        self._roll = wrap_angle(raw_roll - self._roll_trim)
                        self._pitch = max(
                            -self._max_pitch_rad,
                            min(self._max_pitch_rad, raw_pitch - self._pitch_trim),
                        )
                    self._initialized = True

        self._last_estimate = self._build_estimate(
            linear_accel=np.zeros(3, dtype=np.float64),
            accel_norm_g=1.0,
            accel_gated=False,
            stationary=True,
            valid=True,
        )
        return {
            "gyro_bias": self._gyro_bias.copy(),
            "roll_trim": self._roll_trim,
            "pitch_trim": self._pitch_trim,
            "num_gyro_samples": int(valid_gyro.shape[0]),
            "num_accel_samples": num_accel,
        }

    def update(
        self,
        accel_xyz: Sequence[float],
        gyro_xyz: Sequence[float],
        dt: float,
    ) -> ImuEstimate:
        """Process one IMU sample (m/s^2, rad/s, s) and return a filtered ImuEstimate."""
        try:
            accel = np.asarray(accel_xyz, dtype=np.float64).reshape(3)
            gyro = np.asarray(gyro_xyz, dtype=np.float64).reshape(3)
            dt_f = float(dt)
        except (TypeError, ValueError):
            return self._invalid_estimate()

        if (
            not np.all(np.isfinite(accel))
            or not np.all(np.isfinite(gyro))
            or not math.isfinite(dt_f)
            or dt_f < 0.0
        ):
            return self._invalid_estimate()

        dt_clamped = min(dt_f, self._config.max_dt_s)
        cfg = self._config

        accel_norm = float(np.linalg.norm(accel))
        accel_norm_g = accel_norm / cfg.gravity_mps2

        # Bias-corrected body angular velocity (rad/s)
        w_corr = gyro - self._gyro_bias
        gyro_norm = float(np.linalg.norm(w_corr))

        # Dual gate: reject linear-acceleration impulses AND high rotational rates
        # (where lever-arm tangential/centripetal accelerations corrupt gravity direction)
        in_accel_gate = (
            cfg.accel_gate_min_g <= accel_norm_g <= cfg.accel_gate_max_g
            and gyro_norm <= cfg.max_accel_fusion_gyro_rads
        )
        accel_gated = not in_accel_gate

        # Stationary detection & online gyro-bias tracking
        stationary = (
            gyro_norm < cfg.stationary_gyro_thresh_rads
            and abs(accel_norm_g - 1.0) < cfg.stationary_accel_tol_g
        )
        if stationary and cfg.bias_learning_rate > 0.0:
            self._gyro_bias = self._gyro_bias + cfg.bias_learning_rate * w_corr
            w_corr = gyro - self._gyro_bias

        # First-order low-pass filter on bias-corrected angular velocity
        if not self._lpf_initialized or cfg.gyro_lpf_hz <= 0.0 or dt_clamped <= 0.0:
            self._gyro_lpf = w_corr.copy()
            self._lpf_initialized = True
        else:
            tau = 1.0 / (2.0 * math.pi * cfg.gyro_lpf_hz)
            lpf_alpha = dt_clamped / (tau + dt_clamped)
            self._gyro_lpf = self._gyro_lpf + lpf_alpha * (w_corr - self._gyro_lpf)

        # Accelerometer tilt estimate (trimmed)
        if accel_norm > 1e-6:
            raw_roll_acc, raw_pitch_acc = accel_to_roll_pitch(accel)
            roll_acc = wrap_angle(raw_roll_acc - self._roll_trim)
            pitch_acc = max(
                -self._max_pitch_rad,
                min(self._max_pitch_rad, raw_pitch_acc - self._pitch_trim),
            )
        else:
            roll_acc = self._roll
            pitch_acc = self._pitch
            accel_gated = True
            in_accel_gate = False

        # Instant initialization on first valid in-gate accelerometer reading
        if not self._initialized and in_accel_gate:
            self._roll = roll_acc
            self._pitch = pitch_acc
            self._initialized = True
        else:
            # Exact REP-103 Euler-rate integration from bias-corrected body gyro (p, q, r)
            p, q, r = float(w_corr[0]), float(w_corr[1]), float(w_corr[2])
            phi = self._roll
            theta_safe = max(-self._max_pitch_rad, min(self._max_pitch_rad, self._pitch))

            sin_phi = math.sin(phi)
            cos_phi = math.cos(phi)
            cos_theta = math.cos(theta_safe)
            tan_theta = math.tan(theta_safe)

            q_sin_r_cos = q * sin_phi + r * cos_phi
            d_roll = p + tan_theta * q_sin_r_cos
            d_pitch = q * cos_phi - r * sin_phi
            d_yaw = q_sin_r_cos / cos_theta

            roll_gyro = wrap_angle(self._roll + d_roll * dt_clamped)
            pitch_gyro = max(
                -self._max_pitch_rad,
                min(self._max_pitch_rad, self._pitch + d_pitch * dt_clamped),
            )
            yaw_gyro = wrap_angle(self._yaw + d_yaw * dt_clamped)

            if in_accel_gate:
                alpha_eff = self._effective_alpha(accel_norm_g)
                self._roll = wrap_angle(
                    roll_gyro + (1.0 - alpha_eff) * wrap_angle(roll_acc - roll_gyro)
                )
                self._pitch = max(
                    -self._max_pitch_rad,
                    min(
                        self._max_pitch_rad,
                        pitch_gyro + (1.0 - alpha_eff) * (pitch_acc - pitch_gyro),
                    ),
                )
            else:
                # Linear-acceleration spike: pure gyro integration (alpha_eff = 1.0)
                self._roll = roll_gyro
                self._pitch = pitch_gyro

            self._yaw = yaw_gyro

        # Gravity-compensated linear acceleration in body frame using physical attitude
        phys_roll = wrap_angle(self._roll + self._roll_trim)
        phys_pitch = max(
            -self._max_pitch_rad,
            min(self._max_pitch_rad, self._pitch + self._pitch_trim),
        )
        g_body = gravity_body_vector(phys_roll, phys_pitch, cfg.gravity_mps2)
        linear_accel = accel - g_body

        estimate = self._build_estimate(
            linear_accel=linear_accel,
            accel_norm_g=accel_norm_g,
            accel_gated=accel_gated,
            stationary=stationary,
            valid=True,
        )
        self._last_estimate = estimate
        return estimate

    def _effective_alpha(self, accel_norm_g: float) -> float:
        """Compute complementary weight alpha_eff in [alpha, 1.0] inside the accel gate."""
        cfg = self._config
        if not cfg.smooth_gate_taper:
            return cfg.alpha

        delta = accel_norm_g - 1.0
        if delta < 0.0:
            half_width = 1.0 - cfg.accel_gate_min_g
        else:
            half_width = cfg.accel_gate_max_g - 1.0

        if half_width <= 0.0:
            return cfg.alpha

        normalized = min(1.0, abs(delta) / half_width)
        # Cosine taper: 1.0 at 1.0g -> 0.0 at gate boundary
        weight = 0.5 * (1.0 + math.cos(math.pi * normalized))
        return 1.0 - (1.0 - cfg.alpha) * weight

    def _build_estimate(
        self,
        linear_accel: np.ndarray,
        accel_norm_g: float,
        accel_gated: bool,
        stationary: bool,
        valid: bool,
    ) -> ImuEstimate:
        return ImuEstimate(
            roll=self._roll,
            pitch=self._pitch,
            yaw=self._yaw,
            quaternion=rpy_to_quaternion(self._roll, self._pitch, self._yaw),
            angular_velocity=self._gyro_lpf.copy(),
            linear_acceleration=linear_accel.copy(),
            gyro_bias=self._gyro_bias.copy(),
            accel_norm_g=float(accel_norm_g),
            accel_gated=bool(accel_gated),
            stationary=bool(stationary),
            valid=bool(valid),
        )

    def _invalid_estimate(self) -> ImuEstimate:
        prev = self._last_estimate
        return ImuEstimate(
            roll=prev.roll,
            pitch=prev.pitch,
            yaw=prev.yaw,
            quaternion=prev.quaternion.copy(),
            angular_velocity=prev.angular_velocity.copy(),
            linear_acceleration=prev.linear_acceleration.copy(),
            gyro_bias=prev.gyro_bias.copy(),
            accel_norm_g=prev.accel_norm_g,
            accel_gated=prev.accel_gated,
            stationary=prev.stationary,
            valid=False,
        )
