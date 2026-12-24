"""Decoupled roll/pitch PID body-leveling controller for Dingo-X.

Pure Python/math implementation (zero ROS dependency) designed for a unity-gain
kinematic attitude plant: ``theta_world ≈ theta_slope + u_cmd`` under REP-103
conventions, where ``u = +PID(desired - measured)``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional


@dataclass(frozen=True)
class AxisPidConfig:
    """Configuration for a single decoupled attitude axis PID controller."""

    kp: float = 0.40
    ki: float = 2.20
    kd: float = 0.035
    deriv_lpf_hz: float = 15.0
    max_corr_rad: float = 0.26
    anti_windup_limit: float = 0.26
    max_slew_rate_rads: float = 1.8


@dataclass(frozen=True)
class BalancePidConfig:
    """Configuration for the decoupled roll and pitch balance controller."""

    roll: AxisPidConfig = field(default_factory=AxisPidConfig)
    pitch: AxisPidConfig = field(default_factory=AxisPidConfig)
    transition_tau_s: float = 0.15


@dataclass(frozen=True)
class BalanceOutput:
    """Output snapshot of a single balance controller update step."""

    roll_cmd: float
    pitch_cmd: float
    roll_error: float
    pitch_error: float
    saturated_roll: bool
    saturated_pitch: bool
    enabled_blend: float


class DecoupledAxisPid:
    """Single-axis PID with derivative-on-measurement, LPF, conditional clamping,
    and output slew-rate limiting."""

    def __init__(self, config: Optional[AxisPidConfig] = None) -> None:
        self._cfg = config if config is not None else AxisPidConfig()
        self._u_i: float = 0.0
        self._d_filt: float = 0.0
        self._prev_error: Optional[float] = None
        self._last_output: float = 0.0
        self._last_error: float = 0.0
        self._saturated: bool = False

    @property
    def config(self) -> AxisPidConfig:
        return self._cfg

    @property
    def integral_term(self) -> float:
        return self._u_i

    @property
    def last_output(self) -> float:
        return self._last_output

    @property
    def last_error(self) -> float:
        return self._last_error

    @property
    def is_saturated(self) -> bool:
        return self._saturated

    def reset(self) -> None:
        """Reset all internal filter, integrator, and output states."""
        self._u_i = 0.0
        self._d_filt = 0.0
        self._prev_error = None
        self._last_output = 0.0
        self._last_error = 0.0
        self._saturated = False

    def update(
        self,
        desired: float,
        measured: float,
        dt: float,
        measured_rate: Optional[float] = None,
    ) -> float:
        """Compute one PID control step and return the bounded, slew-limited command."""
        if (
            not math.isfinite(desired)
            or not math.isfinite(measured)
            or not math.isfinite(dt)
            or dt <= 0.0
            or (measured_rate is not None and not math.isfinite(measured_rate))
        ):
            return self._last_output

        cfg = self._cfg
        error = desired - measured

        # Derivative term: prefer direct bias-corrected gyro rate (-measured_rate)
        # to eliminate setpoint derivative kick.
        if measured_rate is not None:
            d_raw = -measured_rate
        elif self._prev_error is None:
            d_raw = 0.0
        else:
            d_raw = (error - self._prev_error) / dt

        if cfg.deriv_lpf_hz > 0.0:
            tau_d = 1.0 / (2.0 * math.pi * cfg.deriv_lpf_hz)
            alpha_d = dt / (tau_d + dt)
            self._d_filt += alpha_d * (d_raw - self._d_filt)
        else:
            self._d_filt = d_raw

        # Conditional clamping anti-windup on the integral contribution u_I.
        max_corr = abs(cfg.max_corr_rad)
        aw_limit = abs(cfg.anti_windup_limit)

        u_unsat = cfg.kp * error + self._u_i + cfg.kd * self._d_filt
        sat_high = u_unsat >= max_corr
        sat_low = u_unsat <= -max_corr

        # Integrate unless saturated and error pushes further into saturation.
        if not ((sat_high and error > 0.0) or (sat_low and error < 0.0)):
            self._u_i += cfg.ki * error * dt
            if self._u_i > aw_limit:
                self._u_i = aw_limit
            elif self._u_i < -aw_limit:
                self._u_i = -aw_limit

        u_total = cfg.kp * error + self._u_i + cfg.kd * self._d_filt
        if u_total > max_corr:
            u_clamped = max_corr
            self._saturated = True
        elif u_total < -max_corr:
            u_clamped = -max_corr
            self._saturated = True
        else:
            u_clamped = u_total
            self._saturated = False

        # Output slew-rate limiter.
        if cfg.max_slew_rate_rads > 0.0:
            max_delta = cfg.max_slew_rate_rads * dt
            delta = u_clamped - self._last_output
            if delta > max_delta:
                u_out = self._last_output + max_delta
            elif delta < -max_delta:
                u_out = self._last_output - max_delta
            else:
                u_out = u_clamped
        else:
            u_out = u_clamped

        self._last_output = u_out
        self._last_error = error
        self._prev_error = error
        return u_out


class BalanceController:
    """Decoupled Roll & Pitch PID balance controller with smooth enable/disable blending."""

    def __init__(
        self,
        config: Optional[BalancePidConfig] = None,
        enabled: bool = True,
    ) -> None:
        self._cfg = config if config is not None else BalancePidConfig()
        self._roll_pid = DecoupledAxisPid(self._cfg.roll)
        self._pitch_pid = DecoupledAxisPid(self._cfg.pitch)
        self._enabled: bool = bool(enabled)
        self._blend: float = 1.0 if self._enabled else 0.0
        self._held_roll: float = 0.0
        self._held_pitch: float = 0.0
        self._last_output = BalanceOutput(
            roll_cmd=0.0,
            pitch_cmd=0.0,
            roll_error=0.0,
            pitch_error=0.0,
            saturated_roll=False,
            saturated_pitch=False,
            enabled_blend=self._blend,
        )

    @property
    def config(self) -> BalancePidConfig:
        return self._cfg

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def roll_pid(self) -> DecoupledAxisPid:
        return self._roll_pid

    @property
    def pitch_pid(self) -> DecoupledAxisPid:
        return self._pitch_pid

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable stabilization with smooth fade blending."""
        new_state = bool(enabled)
        if self._enabled and not new_state:
            # Capture current raw commands to fade smoothly toward 0.0 without windup.
            self._held_roll = self._roll_pid.last_output
            self._held_pitch = self._pitch_pid.last_output
        self._enabled = new_state

    def reset(self) -> None:
        """Reset both axis PIDs and blend state."""
        self._roll_pid.reset()
        self._pitch_pid.reset()
        self._held_roll = 0.0
        self._held_pitch = 0.0
        self._blend = 1.0 if self._enabled else 0.0
        self._last_output = BalanceOutput(
            roll_cmd=0.0,
            pitch_cmd=0.0,
            roll_error=0.0,
            pitch_error=0.0,
            saturated_roll=False,
            saturated_pitch=False,
            enabled_blend=self._blend,
        )

    def update(
        self,
        roll_meas: float,
        pitch_meas: float,
        dt: float,
        roll_des: float = 0.0,
        pitch_des: float = 0.0,
        roll_rate: Optional[float] = None,
        pitch_rate: Optional[float] = None,
    ) -> BalanceOutput:
        """Run one decoupled roll/pitch balance update step."""
        if (
            not math.isfinite(dt)
            or dt <= 0.0
            or not math.isfinite(roll_meas)
            or not math.isfinite(pitch_meas)
            or not math.isfinite(roll_des)
            or not math.isfinite(pitch_des)
            or (roll_rate is not None and not math.isfinite(roll_rate))
            or (pitch_rate is not None and not math.isfinite(pitch_rate))
        ):
            return self._last_output

        # Smooth enable/disable blend factor in [0.0, 1.0].
        tau = self._cfg.transition_tau_s
        if tau <= 0.0:
            self._blend = 1.0 if self._enabled else 0.0
        else:
            step = dt / tau
            if self._enabled:
                self._blend = min(1.0, self._blend + step)
            else:
                self._blend = max(0.0, self._blend - step)

        roll_err = roll_des - roll_meas
        pitch_err = pitch_des - pitch_meas

        if self._enabled:
            roll_raw = self._roll_pid.update(roll_des, roll_meas, dt, roll_rate)
            pitch_raw = self._pitch_pid.update(pitch_des, pitch_meas, dt, pitch_rate)
            roll_cmd = self._blend * roll_raw
            pitch_cmd = self._blend * pitch_raw
            sat_roll = self._roll_pid.is_saturated
            sat_pitch = self._pitch_pid.is_saturated
        else:
            if self._blend <= 0.0:
                self._roll_pid.reset()
                self._pitch_pid.reset()
                self._held_roll = 0.0
                self._held_pitch = 0.0
                roll_cmd = 0.0
                pitch_cmd = 0.0
            else:
                roll_cmd = self._blend * self._held_roll
                pitch_cmd = self._blend * self._held_pitch
            sat_roll = False
            sat_pitch = False

        self._last_output = BalanceOutput(
            roll_cmd=roll_cmd,
            pitch_cmd=pitch_cmd,
            roll_error=roll_err,
            pitch_error=pitch_err,
            saturated_roll=sat_roll,
            saturated_pitch=sat_pitch,
            enabled_blend=self._blend,
        )
        return self._last_output
