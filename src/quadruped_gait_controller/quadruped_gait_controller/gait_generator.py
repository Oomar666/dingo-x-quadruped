"""Pure NumPy/math gait state machine, phase scheduler, and trajectory generator.

Strictly implements the Dingo-X Master Architecture Contract
(`docs/ARCHITECTURE_CONTRACT.md`, Sections 1, 2, 5.5, and 5.6) and
`quadruped_bringup/config/dingo_x_params.yaml`:
  - Coordinate convention: ROS REP-103 (+X forward, +Y left, +Z up).
  - Canonical leg order: [0: fl, 1: fr, 2: rl, 3: rr].
  - Modes match `quadruped_interfaces/msg/GaitState.msg` verbatim:
      STAND=0, CRAWL=1, TROT=2, CROUCH=3, ESTOP=4.
  - Foot targets are foot sphere centers expressed in nominal `base_link` frame
    (already incorporating `H_nom = 0.2150 m`, i.e., `z_nom = -(H_nom - r_foot) = -0.2010 m`).
  - Zero ROS dependency (pure Python + NumPy + math) for deterministic unit testing.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, Optional, Sequence, Tuple

import numpy as np

LEG_NAMES: Tuple[str, ...] = ("fl", "fr", "rl", "rr")
LEG_SIGNS: Tuple[Tuple[int, int], ...] = (
    (+1, +1),  # 0: fl (front-left)
    (+1, -1),  # 1: fr (front-right)
    (-1, +1),  # 2: rl (rear-left)
    (-1, -1),  # 3: rr (rear-right)
)

_MAX_REFLEX_OFFSET_M: float = 0.060
_MAX_SWAY_XY_M: float = 0.045


class GaitMode(IntEnum):
    """Gait operating modes matching `quadruped_interfaces/msg/GaitState.msg`."""

    STAND = 0
    CRAWL = 1
    TROT = 2
    CROUCH = 3
    ESTOP = 4


@dataclass
class GaitConfig:
    """Locked Dingo-X gait geometry, timing, and stability defaults (`dingo_x_params.yaml`)."""

    # Robot geometry (m) matching `RobotGeometry` & Section 2.2
    l_body_x: float = 0.2233
    w_body_y: float = 0.1220
    l1: float = 0.0520
    h_nom: float = 0.2150
    h_crouch: float = 0.1450
    r_foot: float = 0.0140

    # Trot parameters (Section 5.6 contract defaults: diagonal pairs fl+rr vs fr+rl)
    trot_freq_hz: float = 1.6
    trot_duty_factor: float = 0.50
    trot_max_stride_m: float = 0.11
    trot_step_height_m: float = 0.038
    trot_max_vx: float = 0.20
    trot_max_vy: float = 0.08
    trot_max_wz: float = 0.75
    trot_phase_offsets: Tuple[float, float, float, float] = (0.0, 0.5, 0.5, 0.0)

    # Crawl parameters (McGhee-Frank optimal creeping sequence: rl -> fl -> rr -> fr)
    # With `leg_phase[i] = (cycle_phase + offset[i]) % 1.0` and swing on `[eff_duty, 1.0)`,
    # offsets (0.50, 0.00, 0.75, 0.25) swing legs in order:
    #   [0.00, 0.25): rl (2)  ->  [0.25, 0.50): fl (0)
    #   [0.50, 0.75): rr (3)  ->  [0.75, 1.00): fr (1)
    # A 4-leg double-support weight-transfer window (`crawl_transfer_phase`) precedes each
    # single-leg lift so the CoM shifts C1-smoothly across the support diagonal with all
    # 4 feet planted, guaranteeing > 15 mm static stability margin on every swing tick.
    crawl_freq_hz: float = 0.65
    crawl_duty_factor: float = 0.75
    crawl_transfer_phase: float = 0.08
    crawl_max_stride_m: float = 0.08
    crawl_step_height_m: float = 0.035
    crawl_max_vx: float = 0.075
    crawl_max_vy: float = 0.035
    crawl_max_wz: float = 0.40
    crawl_phase_offsets: Tuple[float, float, float, float] = (0.50, 0.00, 0.75, 0.25)
    crawl_sway_x_m: float = 0.012
    crawl_sway_y_m: float = 0.022

    # Smooth C1 cosine mode transition & command velocity filtering
    blend_duration_s: float = 0.35
    cmd_filter_tau_s: float = 0.04

    def __post_init__(self) -> None:
        if self.trot_freq_hz <= 0.0 or self.crawl_freq_hz <= 0.0:
            raise ValueError("Gait frequencies must be strictly positive.")
        if not (0.0 < self.trot_duty_factor < 1.0):
            raise ValueError(f"trot_duty_factor must be in (0, 1), got {self.trot_duty_factor}")
        if not (0.75 <= self.crawl_duty_factor < 1.0):
            raise ValueError(
                f"crawl_duty_factor must be in [0.75, 1.0) for single-leg swing, "
                f"got {self.crawl_duty_factor}"
            )
        if not (0.0 <= self.crawl_transfer_phase <= 0.15):
            raise ValueError(
                f"crawl_transfer_phase must be in [0.0, 0.15], got {self.crawl_transfer_phase}"
            )
        if self.blend_duration_s < 0.0:
            raise ValueError("blend_duration_s must be non-negative.")
        if len(self.trot_phase_offsets) != 4 or len(self.crawl_phase_offsets) != 4:
            raise ValueError("Phase offsets must have length 4 ([fl, fr, rl, rr]).")

    @property
    def z_nom(self) -> float:
        """Nominal standing foot sphere center Z in `base_link` (m)."""
        return -(self.h_nom - self.r_foot)

    @property
    def z_crouch(self) -> float:
        """Deep crouch foot sphere center Z in `base_link` (m)."""
        return -(self.h_crouch - self.r_foot)

    @property
    def effective_crawl_duty_factor(self) -> float:
        """Actual per-leg crawl stance fraction including 4-leg weight-transfer pause."""
        return min(0.90, max(self.crawl_duty_factor, 0.75 + self.crawl_transfer_phase))

    @classmethod
    def from_robot_geometry(cls, geometry: Any, **kwargs: Any) -> "GaitConfig":
        """Build a `GaitConfig` inheriting geometry fields from `RobotGeometry`."""
        return cls(
            l_body_x=float(geometry.l_body_x),
            w_body_y=float(geometry.w_body_y),
            l1=float(geometry.l1),
            h_nom=float(geometry.h_nom),
            h_crouch=float(getattr(geometry, "h_crouch", 0.1450)),
            r_foot=float(geometry.r_foot),
            **kwargs,
        )


@dataclass
class GaitCommand:
    """Body-frame velocity command `(vx, vy, wz)` matching `geometry_msgs/Twist`."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass
class GaitStepOutput:
    """Single-tick output of `GaitGenerator.step()` matching `FootTargets` & `GaitState`."""

    foot_positions_body: np.ndarray  # shape (4, 3), float64, base_link frame (m)
    in_stance: np.ndarray            # shape (4,), bool, leg order [fl, fr, rl, rr]
    z_reflex_offset: np.ndarray      # shape (4,), float64 (m)
    mode: GaitMode
    cycle_phase: float               # [0.0, 1.0)
    leg_phase: np.ndarray            # shape (4,), float64 in [0.0, 1.0)
    gait_frequency_hz: float
    duty_factor: float


def cycloidal_horizontal(s: float) -> float:
    """C2-smooth cycloidal horizontal interpolation `u(s) = s - sin(2*pi*s)/(2*pi)`."""
    s_c = max(0.0, min(1.0, float(s)))
    return s_c - math.sin(2.0 * math.pi * s_c) / (2.0 * math.pi)


def cycloidal_vertical(s: float, step_height_m: float) -> float:
    """C1-smooth cycloidal lift `z(s) = h * 0.5 * (1 - cos(2*pi*s))`."""
    s_c = max(0.0, min(1.0, float(s)))
    return step_height_m * 0.5 * (1.0 - math.cos(2.0 * math.pi * s_c))


def cosine_blend(u: float) -> float:
    """C1-smooth cosine interpolation `w(u) = 0.5 * (1 - cos(pi * u))` on `[0, 1]`."""
    u_c = max(0.0, min(1.0, float(u)))
    return 0.5 * (1.0 - math.cos(math.pi * u_c))


class GaitGenerator:
    """Stateful pure-NumPy gait scheduler, trajectory generator, and CoM sway planner."""

    def __init__(self, config: Optional[GaitConfig] = None) -> None:
        self.config: GaitConfig = config if config is not None else GaitConfig()

        # Precompute nominal standing foot sphere centers in `base_link` (4, 3)
        self._nom_feet_body: np.ndarray = self._compute_nominal_feet(self.config.z_nom)
        self._crouch_feet_body: np.ndarray = self._compute_nominal_feet(self.config.z_crouch)

        # Active state machine variables
        self._mode: GaitMode = GaitMode.STAND
        self._cycle_phase: float = 0.0
        self._active_freq_hz: float = 0.0
        self._active_step_height_m: float = 0.0

        # Mode-specific runtime overrides (0.0 -> use config default)
        self._trot_freq_override: float = 0.0
        self._trot_height_override: float = 0.0
        self._crawl_freq_override: float = 0.0
        self._crawl_height_override: float = 0.0

        # C1 cosine mode-transition blender state
        self._last_feet: np.ndarray = self._nom_feet_body.copy()
        self._blend_start_feet: np.ndarray = self._nom_feet_body.copy()
        self._blend_elapsed: float = self.config.blend_duration_s
        self._blend_active: bool = False

        # E-stop frozen pose
        self._estop_hold_feet: np.ndarray = self._nom_feet_body.copy()

        # Filtered body velocity command [vx, vy, wz]
        self._cmd_filtered: np.ndarray = np.zeros(3, dtype=float)

        # Crawl CoM sway state (smooth fallback when transfer_phase == 0)
        self._last_sway_xy: np.ndarray = np.zeros(2, dtype=float)

        # Per-leg early-touchdown reflex latch state (Phase 10 hook)
        self._prev_in_stance: np.ndarray = np.ones(4, dtype=bool)
        self._early_td_latched: np.ndarray = np.zeros(4, dtype=bool)
        self._early_td_z_arrest: np.ndarray = np.zeros(4, dtype=float)

    def _compute_nominal_feet(self, z_val: float) -> np.ndarray:
        """Compute nominal 4x3 foot sphere center array in `base_link`."""
        half_x = 0.5 * self.config.l_body_x
        half_y = 0.5 * self.config.w_body_y + self.config.l1
        feet = np.empty((4, 3), dtype=float)
        for i, (x_sign, y_sign) in enumerate(LEG_SIGNS):
            feet[i, 0] = x_sign * half_x
            feet[i, 1] = y_sign * half_y
            feet[i, 2] = z_val
        return feet

    @property
    def mode(self) -> GaitMode:
        """Return currently active `GaitMode`."""
        return self._mode

    @property
    def nominal_feet_body(self) -> np.ndarray:
        """Return a copy of nominal standing foot sphere centers `(4, 3)` in `base_link`."""
        return self._nom_feet_body.copy()

    @property
    def crouch_feet_body(self) -> np.ndarray:
        """Return a copy of deep crouch foot sphere centers `(4, 3)` in `base_link`."""
        return self._crouch_feet_body.copy()

    def _start_blend(self) -> None:
        """Snapshot current foot pose to initiate a C1 cosine transition blend."""
        self._blend_start_feet = self._last_feet.copy()
        self._blend_elapsed = 0.0
        self._blend_active = self.config.blend_duration_s > 0.0

    def _clear_reflex_latches(self) -> None:
        self._early_td_latched[:] = False
        self._early_td_z_arrest[:] = 0.0

    def set_mode(
        self,
        mode: GaitMode | int,
        frequency_hz: float = 0.0,
        step_height_m: float = 0.0,
    ) -> Tuple[bool, str]:
        """Switch active gait mode with smooth C1 cosine foot blending.

        Parameters
        ----------
        mode : GaitMode | int
            Target mode (`STAND=0, CRAWL=1, TROT=2, CROUCH=3, ESTOP=4`).
        frequency_hz : float, default=0.0
            Optional positive frequency override for `CRAWL`/`TROT` (`0.0` keeps default).
        step_height_m : float, default=0.0
            Optional positive step-height override for `CRAWL`/`TROT` (`0.0` keeps default).

        Returns
        -------
        (success, message) : Tuple[bool, str]
        """
        try:
            target = GaitMode(int(mode))
        except ValueError:
            return False, f"Invalid gait mode: {mode!r}"

        if frequency_hz < 0.0 or not math.isfinite(frequency_hz):
            return False, f"Invalid frequency_hz: {frequency_hz!r}"
        if step_height_m < 0.0 or not math.isfinite(step_height_m):
            return False, f"Invalid step_height_m: {step_height_m!r}"

        if target == GaitMode.ESTOP:
            self.set_estop(True)
            return True, "E-STOP engaged."

        if self._mode == GaitMode.ESTOP:
            return False, "Cannot change gait mode while E-STOP is active; clear E-STOP first."

        # Update optional per-mode overrides
        if target == GaitMode.TROT:
            if frequency_hz > 0.0:
                self._trot_freq_override = float(frequency_hz)
            if step_height_m > 0.0:
                self._trot_height_override = float(step_height_m)
        elif target == GaitMode.CRAWL:
            if frequency_hz > 0.0:
                self._crawl_freq_override = float(frequency_hz)
            if step_height_m > 0.0:
                self._crawl_height_override = float(step_height_m)

        if target != self._mode:
            self._start_blend()
            self._clear_reflex_latches()
            # Reset cycle phase on mode entry: CRAWL parks at the start of rl's swing
            # (`eff_duty - 0.75`) while the C1 blend smoothly plants all 4 feet and shifts
            # CoM into the {fl, fr, rr} tripod before the very first foot lift.
            if target == GaitMode.CRAWL:
                self._cycle_phase = max(0.0, self.config.effective_crawl_duty_factor - 0.75)
            elif target in (GaitMode.TROT, GaitMode.STAND, GaitMode.CROUCH):
                self._cycle_phase = 0.0
            if target in (GaitMode.STAND, GaitMode.CROUCH):
                self._cmd_filtered[:] = 0.0
            self._mode = target

        return True, f"Switched gait mode to {target.name}."

    def set_estop(self, active: bool) -> Tuple[bool, str]:
        """Engage or clear software E-STOP.

        Engaging E-STOP immediately freezes the commanded foot positions in place.
        Clearing E-STOP smoothly blends back to `GaitMode.STAND`.
        """
        if active:
            if self._mode != GaitMode.ESTOP:
                self._estop_hold_feet = self._last_feet.copy()
                self._mode = GaitMode.ESTOP
                self._blend_active = False
                self._cmd_filtered[:] = 0.0
                self._clear_reflex_latches()
            return True, "E-STOP active: holding current pose."

        if self._mode == GaitMode.ESTOP:
            self._last_feet = self._estop_hold_feet.copy()
            self._mode = GaitMode.STAND
            self._cycle_phase = 0.0
            self._cmd_filtered[:] = 0.0
            self._clear_reflex_latches()
            self._start_blend()
            return True, "E-STOP cleared: smoothly returning to STAND."

        return True, "E-STOP already inactive."

    def reset_to_stand(self) -> Tuple[bool, str]:
        """Smoothly blend all four feet back to nominal standing height (`H_nom`)."""
        if self._mode == GaitMode.ESTOP:
            return False, "Cannot reset pose while E-STOP is active; clear E-STOP first."

        self._trot_freq_override = 0.0
        self._trot_height_override = 0.0
        self._crawl_freq_override = 0.0
        self._crawl_height_override = 0.0
        self._cmd_filtered[:] = 0.0
        self._cycle_phase = 0.0
        self._clear_reflex_latches()
        self._start_blend()
        self._mode = GaitMode.STAND
        return True, "Resetting smoothly to nominal STAND pose."

    def _current_gait_params(self) -> Tuple[float, float, float, float, float, float, float, Tuple[float, ...]]:
        """Return `(freq, eff_duty, max_stride, step_height, max_vx, max_vy, max_wz, offsets)`."""
        c = self.config
        if self._mode == GaitMode.TROT:
            freq = self._trot_freq_override if self._trot_freq_override > 0.0 else c.trot_freq_hz
            height = (
                self._trot_height_override
                if self._trot_height_override > 0.0
                else c.trot_step_height_m
            )
            return (
                freq,
                c.trot_duty_factor,
                c.trot_max_stride_m,
                height,
                c.trot_max_vx,
                c.trot_max_vy,
                c.trot_max_wz,
                c.trot_phase_offsets,
            )
        if self._mode == GaitMode.CRAWL:
            freq = self._crawl_freq_override if self._crawl_freq_override > 0.0 else c.crawl_freq_hz
            height = (
                self._crawl_height_override
                if self._crawl_height_override > 0.0
                else c.crawl_step_height_m
            )
            return (
                freq,
                c.effective_crawl_duty_factor,
                c.crawl_max_stride_m,
                height,
                c.crawl_max_vx,
                c.crawl_max_vy,
                c.crawl_max_wz,
                c.crawl_phase_offsets,
            )
        return (0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0))

    def _compute_yaw_arc_strides(
        self,
        vx: float,
        vy: float,
        wz: float,
        t_stance: float,
        max_stride_m: float,
    ) -> np.ndarray:
        """Compute per-leg 2D stride vectors `(4, 2)` with uniform radial scaling."""
        strides = np.empty((4, 2), dtype=float)
        for i in range(4):
            x_nom = self._nom_feet_body[i, 0]
            y_nom = self._nom_feet_body[i, 1]
            v_leg_x = vx - wz * y_nom
            v_leg_y = vy + wz * x_nom
            strides[i, 0] = v_leg_x * t_stance
            strides[i, 1] = v_leg_y * t_stance

        norms = np.linalg.norm(strides, axis=1)
        max_norm = float(np.max(norms))
        if max_norm > max_stride_m and max_norm > 1e-12:
            strides *= max_stride_m / max_norm
        return strides

    def _crawl_sway_target_for_swing_leg(
        self, swing_leg_idx: int, unswayed_feet_xy: np.ndarray
    ) -> np.ndarray:
        """Compute desired body CoM shift `(cx, cy)` inside the 3-leg support triangle.

        When `swing_leg_idx` lifts, the diagonally opposite stance leg is `3 - swing_leg_idx`
        and the remaining two stance legs form the triangle's hypotenuse diagonal.
        Shifting the body CoM to `diag_mid + [x_opp * sway_x, y_opp * sway_y]` keeps the
        projected CoM strictly inside the active 3-leg support triangle across forward,
        backward, lateral, and yaw crawl motions.
        """
        opp_idx = 3 - swing_leg_idx
        diag_indices = [j for j in range(4) if j != swing_leg_idx and j != opp_idx]
        diag_mid = 0.5 * (unswayed_feet_xy[diag_indices[0]] + unswayed_feet_xy[diag_indices[1]])
        x_opp_sign, y_opp_sign = LEG_SIGNS[opp_idx]

        target = np.array(
            [
                diag_mid[0] + x_opp_sign * self.config.crawl_sway_x_m,
                diag_mid[1] + y_opp_sign * self.config.crawl_sway_y_m,
            ],
            dtype=float,
        )
        return np.clip(target, -_MAX_SWAY_XY_M, _MAX_SWAY_XY_M)

    def _compute_crawl_com_sway(
        self,
        leg_phase: np.ndarray,
        eff_duty: float,
        unswayed_feet_xy: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        """Compute smooth C1 body CoM sway `(cx, cy)` synchronized to crawl phase."""
        # Identify the leg in the active quarter-cycle slot [0.75, 1.0)
        slot_mask = leg_phase >= 0.75
        if np.any(slot_mask):
            next_leg = int(np.argmax(leg_phase))
            next_phase = float(leg_phase[next_leg])
        else:
            next_leg = int(np.argmax(leg_phase))
            next_phase = float(leg_phase[next_leg])

        target_next = self._crawl_sway_target_for_swing_leg(next_leg, unswayed_feet_xy)

        transfer_span = eff_duty - 0.75
        if transfer_span > 1e-6:
            if next_phase >= eff_duty:
                # Active 3-leg swing: hold CoM cleanly inside active support triangle
                sway = target_next
            else:
                # 4-leg double-support weight-transfer window [0.75, eff_duty):
                # Identify the leg that most recently finished swinging (smallest leg_phase).
                prev_leg = int(np.argmin(leg_phase))
                target_prev = self._crawl_sway_target_for_swing_leg(prev_leg, unswayed_feet_xy)
                u_tr = (next_phase - 0.75) / transfer_span
                w = cosine_blend(u_tr)
                sway = (1.0 - w) * target_prev + w * target_next
        else:
            # Fallback smooth exponential filter when transfer_phase == 0.0
            tau = 0.06
            alpha = 1.0 - math.exp(-dt / tau) if dt > 0.0 else 1.0
            sway = (1.0 - alpha) * self._last_sway_xy + alpha * target_next

        self._last_sway_xy = sway.copy()
        return sway

    @staticmethod
    def _extract_early_touchdown(contact_state: Any) -> Optional[np.ndarray]:
        """Extract boolean `(4,)` `early_touchdown` array from dict or ROS message."""
        if contact_state is None:
            return None
        if isinstance(contact_state, dict):
            raw = contact_state.get("early_touchdown")
        else:
            raw = getattr(contact_state, "early_touchdown", None)
        if raw is None:
            return None
        arr = np.asarray(raw, dtype=bool)
        if arr.shape != (4,):
            raise ValueError(f"contact_state.early_touchdown must have shape (4,), got {arr.shape}")
        return arr

    def step(
        self,
        dt: float,
        cmd: Optional[GaitCommand] = None,
        contact_state: Any = None,
        z_reflex_override: Optional[Sequence[float] | np.ndarray] = None,
    ) -> GaitStepOutput:
        """Advance the gait generator by `dt` seconds and return target foot positions.

        Parameters
        ----------
        dt : float
            Timestep in seconds (must be finite and `>= 0.0`).
        cmd : GaitCommand, optional
            Desired body velocity `(vx, vy, wz)`. Defaults to zero velocity.
        contact_state : dict or FootContacts-like object, optional
            Phase 10 hook accepting `early_touchdown[4]` booleans to arrest downward
            swing height upon premature ground contact.
        z_reflex_override : array_like of shape (4,), optional
            Phase 10 hook for direct per-leg vertical terrain-adaptation offsets (m).
        """
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError(f"dt must be finite and non-negative, got {dt!r}")

        cmd_in = cmd if cmd is not None else GaitCommand()
        if not (
            math.isfinite(cmd_in.vx)
            and math.isfinite(cmd_in.vy)
            and math.isfinite(cmd_in.wz)
        ):
            raise ValueError(f"GaitCommand contains non-finite values: {cmd_in}")

        early_td = self._extract_early_touchdown(contact_state)

        z_override = np.zeros(4, dtype=float)
        if z_reflex_override is not None:
            z_override = np.asarray(z_reflex_override, dtype=float)
            if z_override.shape != (4,):
                raise ValueError(
                    f"z_reflex_override must have shape (4,), got {z_override.shape}"
                )
            if not np.all(np.isfinite(z_override)):
                raise ValueError("z_reflex_override contains non-finite values.")
            z_override = np.clip(z_override, -_MAX_REFLEX_OFFSET_M, _MAX_REFLEX_OFFSET_M)

        # 1. Software E-STOP: freeze immediately with zero motion
        if self._mode == GaitMode.ESTOP:
            return GaitStepOutput(
                foot_positions_body=self._estop_hold_feet.copy(),
                in_stance=np.ones(4, dtype=bool),
                z_reflex_offset=np.zeros(4, dtype=float),
                mode=GaitMode.ESTOP,
                cycle_phase=float(self._cycle_phase),
                leg_phase=np.zeros(4, dtype=float),
                gait_frequency_hz=0.0,
                duty_factor=1.0,
            )

        # 2. Static modes (STAND / CROUCH)
        if self._mode in (GaitMode.STAND, GaitMode.CROUCH):
            raw_feet = (
                self._nom_feet_body.copy()
                if self._mode == GaitMode.STAND
                else self._crouch_feet_body.copy()
            )
            in_stance = np.ones(4, dtype=bool)
            leg_phase = np.zeros(4, dtype=float)
            freq_hz = 0.0
            duty = 1.0
            z_reflex = z_override.copy()
            raw_feet[:, 2] += z_reflex
        else:
            # 3. Dynamic / static locomotion modes (TROT / CRAWL)
            (
                freq_hz,
                duty,
                max_stride_m,
                step_height_m,
                max_vx,
                max_vy,
                max_wz,
                offsets,
            ) = self._current_gait_params()

            # Clamp and smoothly filter body velocity command
            cmd_clamped = np.array(
                [
                    max(-max_vx, min(max_vx, float(cmd_in.vx))),
                    max(-max_vy, min(max_vy, float(cmd_in.vy))),
                    max(-max_wz, min(max_wz, float(cmd_in.wz))),
                ],
                dtype=float,
            )
            tau = self.config.cmd_filter_tau_s
            if tau > 1e-6 and dt > 0.0:
                alpha_cmd = 1.0 - math.exp(-dt / tau)
                self._cmd_filtered += alpha_cmd * (cmd_clamped - self._cmd_filtered)
            else:
                self._cmd_filtered = cmd_clamped

            # Advance global normalized gait phase [0.0, 1.0).
            # While blending into CRAWL, hold phase at the pre-lift weight-transfer end
            # so all 4 feet plant and CoM shifts into the first tripod before rl lifts.
            crawl_prelift_blend = self._mode == GaitMode.CRAWL and self._blend_active
            if not crawl_prelift_blend:
                self._cycle_phase = (self._cycle_phase + dt * freq_hz) % 1.0
            leg_phase = np.array(
                [(self._cycle_phase + offsets[i]) % 1.0 for i in range(4)],
                dtype=float,
            )
            in_stance = np.ones(4, dtype=bool) if crawl_prelift_blend else (leg_phase < duty)

            t_stance = duty / freq_hz
            strides = self._compute_yaw_arc_strides(
                vx=float(self._cmd_filtered[0]),
                vy=float(self._cmd_filtered[1]),
                wz=float(self._cmd_filtered[2]),
                t_stance=t_stance,
                max_stride_m=max_stride_m,
            )

            raw_feet = self._nom_feet_body.copy()
            z_reflex = z_override.copy()

            for i in range(4):
                if in_stance[i]:
                    # Reset early-touchdown latch cleanly when returning to stance
                    self._early_td_latched[i] = False
                    self._early_td_z_arrest[i] = 0.0

                    s_st = float(leg_phase[i]) / duty
                    # Linear stance sweep: +0.5*stride -> -0.5*stride in base_link
                    raw_feet[i, 0] += (0.5 - s_st) * strides[i, 0]
                    raw_feet[i, 1] += (0.5 - s_st) * strides[i, 1]
                    z_lift = 0.0
                else:
                    # Starting a fresh swing clears any stale latch
                    if self._prev_in_stance[i]:
                        self._early_td_latched[i] = False
                        self._early_td_z_arrest[i] = 0.0

                    s_sw = (float(leg_phase[i]) - duty) / (1.0 - duty)
                    u = cycloidal_horizontal(s_sw)
                    raw_feet[i, 0] += (u - 0.5) * strides[i, 0]
                    raw_feet[i, 1] += (u - 0.5) * strides[i, 1]

                    z_nom_swing = cycloidal_vertical(s_sw, step_height_m)

                    # Phase 10 early-touchdown arrest hook: freeze downward swing height
                    if early_td is not None and bool(early_td[i]) and not self._early_td_latched[i]:
                        self._early_td_latched[i] = True
                        self._early_td_z_arrest[i] = z_nom_swing

                    if self._early_td_latched[i]:
                        z_lift = self._early_td_z_arrest[i]
                        z_reflex[i] = np.clip(
                            z_override[i] + (z_lift - z_nom_swing),
                            -_MAX_REFLEX_OFFSET_M,
                            _MAX_REFLEX_OFFSET_M,
                        )
                    else:
                        z_lift = z_nom_swing

                raw_feet[i, 2] = self.config.z_nom + z_lift + z_override[i]

            # Apply analytical CoM sway during CRAWL (shift all 4 feet by -sway_xy)
            if self._mode == GaitMode.CRAWL:
                sway_xy = self._compute_crawl_com_sway(
                    leg_phase=leg_phase,
                    eff_duty=duty,
                    unswayed_feet_xy=raw_feet[:, :2],
                    dt=dt,
                )
                raw_feet[:, 0] -= sway_xy[0]
                raw_feet[:, 1] -= sway_xy[1]

            self._prev_in_stance = in_stance.copy()

        # 4. Smooth C1 cosine blending on mode transitions
        if self._blend_active:
            self._blend_elapsed += dt
            if self._blend_elapsed >= self.config.blend_duration_s:
                self._blend_active = False
                out_feet = raw_feet
            else:
                w = cosine_blend(self._blend_elapsed / self.config.blend_duration_s)
                out_feet = (1.0 - w) * self._blend_start_feet + w * raw_feet
        else:
            out_feet = raw_feet

        self._last_feet = out_feet.copy()

        return GaitStepOutput(
            foot_positions_body=out_feet,
            in_stance=in_stance,
            z_reflex_offset=z_reflex,
            mode=self._mode,
            cycle_phase=float(self._cycle_phase),
            leg_phase=leg_phase,
            gait_frequency_hz=float(freq_hz),
            duty_factor=float(duty),
        )
