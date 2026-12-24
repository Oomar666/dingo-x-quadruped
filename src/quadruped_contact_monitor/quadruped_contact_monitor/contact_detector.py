"""Pure NumPy/math foot contact debouncer and terrain-adaptation reflex state machine.

Implements Section 5.5 & Section 5.6 of `docs/ARCHITECTURE_CONTRACT.md` with zero ROS
dependency for deterministic unit testing:
  - Canonical leg order: `[0: fl, 1: fr, 2: rl, 3: rr]`.
  - Per-leg debounce state machine (`debounce_cycles` consecutive matching ticks).
  - Early-touchdown reflex during late swing (`swing_progress >= early_phase_min`).
  - Late-touchdown / step-down reflex during stance when contact is missing, with smooth
    stance hold and swing decay back toward nominal height `z_nom`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class ContactConfig:
    """Configuration for per-leg contact debouncing and terrain-adaptation reflexes."""

    force_threshold_n: float = 1.5
    debounce_cycles: int = 2
    early_phase_min: float = 0.55
    late_phase_min: float = 0.16
    late_phase_max: float = 0.72
    max_stepdown_m: float = 0.045
    stepdown_rate_mps: float = 0.18
    decay_rate_mps: float = 0.25
    z_nom: float = -0.201

    def __post_init__(self) -> None:
        if not math.isfinite(self.force_threshold_n) or self.force_threshold_n < 0.0:
            raise ValueError(
                f"force_threshold_n must be finite and >= 0, got {self.force_threshold_n}"
            )
        if int(self.debounce_cycles) < 1:
            raise ValueError(f"debounce_cycles must be >= 1, got {self.debounce_cycles}")
        if not math.isfinite(self.early_phase_min) or not (0.0 <= self.early_phase_min <= 1.0):
            raise ValueError(
                f"early_phase_min must be in [0.0, 1.0], got {self.early_phase_min}"
            )
        if not math.isfinite(self.late_phase_min) or not (0.0 <= self.late_phase_min <= 1.0):
            raise ValueError(
                f"late_phase_min must be in [0.0, 1.0], got {self.late_phase_min}"
            )
        if (
            not math.isfinite(self.late_phase_max)
            or not (self.late_phase_min <= self.late_phase_max <= 1.0)
        ):
            raise ValueError(
                f"late_phase_max must be in [late_phase_min, 1.0], got {self.late_phase_max}"
            )
        if not math.isfinite(self.max_stepdown_m) or self.max_stepdown_m < 0.0:
            raise ValueError(
                f"max_stepdown_m must be finite and >= 0, got {self.max_stepdown_m}"
            )
        if not math.isfinite(self.stepdown_rate_mps) or self.stepdown_rate_mps < 0.0:
            raise ValueError(
                f"stepdown_rate_mps must be finite and >= 0, got {self.stepdown_rate_mps}"
            )
        if not math.isfinite(self.decay_rate_mps) or self.decay_rate_mps < 0.0:
            raise ValueError(
                f"decay_rate_mps must be finite and >= 0, got {self.decay_rate_mps}"
            )
        if not math.isfinite(self.z_nom):
            raise ValueError(f"z_nom must be finite, got {self.z_nom}")


@dataclass(frozen=True)
class ContactSnapshot:
    """Single-tick output of `ContactDetector.update()`."""

    in_contact: np.ndarray               # shape (4,), bool
    normal_force_n: np.ndarray           # shape (4,), float64
    early_touchdown: np.ndarray          # shape (4,), bool
    late_touchdown: np.ndarray           # shape (4,), bool
    contact_z_estimate: np.ndarray       # shape (4,), float64 (base_link frame, m)
    z_stepdown_offset: np.ndarray        # shape (4,), float64 in [-max_stepdown_m, 0.0]
    unexpected_contact_loss: np.ndarray  # shape (4,), bool


class ContactDetector:
    """Stateful per-leg contact debouncer and early/late-touchdown reflex detector."""

    def __init__(self, config: Optional[ContactConfig] = None) -> None:
        self._cfg: ContactConfig = config if config is not None else ContactConfig()
        self._in_contact: np.ndarray = np.zeros(4, dtype=bool)
        self._debounce_count: np.ndarray = np.zeros(4, dtype=int)
        self._z_stepdown_offset: np.ndarray = np.zeros(4, dtype=float)
        self._contact_z_estimate: np.ndarray = np.full(4, self._cfg.z_nom, dtype=float)

    @property
    def config(self) -> ContactConfig:
        return self._cfg

    def reset(self) -> None:
        """Reset all debounce counters, contact states, and step-down offsets."""
        self._in_contact[:] = False
        self._debounce_count[:] = 0
        self._z_stepdown_offset[:] = 0.0
        self._contact_z_estimate[:] = self._cfg.z_nom

    def update(
        self,
        raw_contact_4: Sequence[bool] | np.ndarray,
        normal_force_4: Sequence[float] | np.ndarray,
        expected_stance_4: Sequence[bool] | np.ndarray,
        leg_phase_4: Sequence[float] | np.ndarray,
        duty_factor: float,
        foot_z_body_4: Sequence[float] | np.ndarray,
        dt: float,
        reflex_enabled: bool = True,
    ) -> ContactSnapshot:
        """Advance debounce and reflex state machines by `dt` seconds."""
        raw_contact = np.asarray(raw_contact_4, dtype=bool)
        normal_force = np.asarray(normal_force_4, dtype=float)
        expected_stance = np.asarray(expected_stance_4, dtype=bool)
        leg_phase = np.asarray(leg_phase_4, dtype=float)
        foot_z = np.asarray(foot_z_body_4, dtype=float)

        for name, arr in (
            ("raw_contact_4", raw_contact),
            ("normal_force_4", normal_force),
            ("expected_stance_4", expected_stance),
            ("leg_phase_4", leg_phase),
            ("foot_z_body_4", foot_z),
        ):
            if arr.shape != (4,):
                raise ValueError(f"{name} must have shape (4,), got {arr.shape}")

        dt_safe = float(dt) if (math.isfinite(dt) and dt > 0.0) else 0.0
        duty_safe = float(duty_factor) if math.isfinite(duty_factor) else 1.0
        duty_safe = max(0.0, min(1.0, duty_safe))

        cfg = self._cfg
        force_out = np.zeros(4, dtype=float)
        early_td = np.zeros(4, dtype=bool)
        late_td = np.zeros(4, dtype=bool)
        unexpected_loss = np.zeros(4, dtype=bool)

        for i in range(4):
            f_i = float(normal_force[i])
            if not math.isfinite(f_i) or f_i < 0.0:
                f_i = 0.0
            raw_active = bool(raw_contact[i]) and (f_i >= cfg.force_threshold_n)
            force_out[i] = f_i if bool(raw_contact[i]) else 0.0

            # Per-leg debounce state machine (require debounce_cycles consecutive matching ticks)
            if raw_active != bool(self._in_contact[i]):
                self._debounce_count[i] += 1
                if self._debounce_count[i] >= cfg.debounce_cycles:
                    self._in_contact[i] = raw_active
                    self._debounce_count[i] = 0
            else:
                self._debounce_count[i] = 0

            in_c = bool(self._in_contact[i])
            exp_st = bool(expected_stance[i])
            unexpected_loss[i] = exp_st and (not in_c)

            # Compute normalized swing/stance progress in [0.0, 1.0]
            phase_i = float(leg_phase[i]) if math.isfinite(leg_phase[i]) else 0.0
            if not exp_st and duty_safe < 1.0 - 1e-9:
                swing_progress = max(0.0, min(1.0, (phase_i - duty_safe) / (1.0 - duty_safe)))
                stance_progress = 0.0
            elif exp_st and duty_safe > 1e-9:
                swing_progress = 0.0
                stance_progress = max(0.0, min(1.0, phase_i / duty_safe))
            else:
                swing_progress = 0.0
                stance_progress = 1.0

            fz_i = float(foot_z[i]) if math.isfinite(foot_z[i]) else cfg.z_nom

            if not reflex_enabled:
                early_td[i] = False
                late_td[i] = False
                self._z_stepdown_offset[i] = min(
                    0.0, self._z_stepdown_offset[i] + cfg.decay_rate_mps * dt_safe
                )
                self._contact_z_estimate[i] = cfg.z_nom + self._z_stepdown_offset[i]
                continue

            if not exp_st:
                # Swing phase
                late_td[i] = False
                if swing_progress >= cfg.early_phase_min and in_c:
                    # Early-touchdown reflex
                    early_td[i] = True
                    self._contact_z_estimate[i] = fz_i
                else:
                    # Smoothly decay any prior step-down offset back toward 0.0
                    early_td[i] = False
                    self._z_stepdown_offset[i] = min(
                        0.0, self._z_stepdown_offset[i] + cfg.decay_rate_mps * dt_safe
                    )
                    self._contact_z_estimate[i] = cfg.z_nom + self._z_stepdown_offset[i]
            else:
                # Stance phase
                early_td[i] = False
                if (not in_c) and (cfg.late_phase_min <= stance_progress <= cfg.late_phase_max):
                    # Late-touchdown / step-down reflex (mid-stance window; suppresses
                    # touchdown settle lag and pre-liftoff unloading false triggers)
                    late_td[i] = True
                    self._z_stepdown_offset[i] = max(
                        -cfg.max_stepdown_m,
                        self._z_stepdown_offset[i] - cfg.stepdown_rate_mps * dt_safe,
                    )
                    self._contact_z_estimate[i] = cfg.z_nom + self._z_stepdown_offset[i]
                else:
                    # Contact established (or inside initial touchdown settle grace): hold
                    late_td[i] = False
                    self._contact_z_estimate[i] = cfg.z_nom + self._z_stepdown_offset[i]

        return ContactSnapshot(
            in_contact=self._in_contact.copy(),
            normal_force_n=force_out,
            early_touchdown=early_td,
            late_touchdown=late_td,
            contact_z_estimate=self._contact_z_estimate.copy(),
            z_stepdown_offset=self._z_stepdown_offset.copy(),
            unexpected_contact_loss=unexpected_loss,
        )
