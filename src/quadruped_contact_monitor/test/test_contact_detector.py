"""Unit tests for quadruped_contact_monitor.contact_detector (ContactDetector).

Verifies:
  1. Debounce state machine (`debounce_cycles = 2`):
     - Single-tick contact glitch is rejected.
     - 2 consecutive ticks above `force_threshold_n` latch `in_contact = True`.
     - Single-tick drop glitch is rejected; 2 consecutive ticks clear `in_contact`.
  2. Early-Touchdown Reflex:
     - Contact during late swing (`swing_progress >= 0.55`) latches `early_touchdown = True`
       and records `contact_z_estimate = foot_z_body`.
     - Contact during early swing (`swing_progress < 0.55`) does NOT trigger false early touchdown.
  3. Late-Touchdown / Step-Down Reflex:
     - Missing contact during stance extends `z_stepdown_offset` downward at `-0.18 m/s`.
     - Strictly caps at `-0.045 m`.
     - Freezes once contact is established (`in_contact = True`).
     - Decays cleanly back to `0.0 m` during swing.
  4. `reflex_enabled = False`:
     - Cleanly disables early/late reflex flags and decays offsets while preserving
       accurate `in_contact` telemetry.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from quadruped_contact_monitor.contact_detector import ContactConfig, ContactDetector  # noqa: E402


def _make_detector() -> ContactDetector:
    return ContactDetector(
        ContactConfig(
            force_threshold_n=1.5,
            debounce_cycles=2,
            early_phase_min=0.55,
            max_stepdown_m=0.045,
            stepdown_rate_mps=0.18,
            decay_rate_mps=0.25,
            z_nom=-0.201,
        )
    )


def test_debounce_rejects_single_tick_glitch_and_latches_on_two_ticks() -> None:
    det = _make_detector()
    exp_stance = [True, True, True, True]
    phases = [0.1, 0.1, 0.1, 0.1]
    foot_z = [-0.201] * 4
    dt = 0.01

    # Single-tick contact glitch on leg 0 (fl) -> rejected
    snap1 = det.update([True, False, False, False], [6.0, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert not snap1.in_contact[0]

    # Glitch disappears next tick -> counter resets, still False
    snap2 = det.update([False, False, False, False], [0.0, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert not snap2.in_contact[0]

    # Force below threshold (1.0 N < 1.5 N) for 2 ticks -> still rejected
    for _ in range(2):
        snap_low = det.update([True, False, False, False], [1.0, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert not snap_low.in_contact[0]

    # Two consecutive ticks above threshold -> latches in_contact = True
    snap3 = det.update([True, False, False, False], [7.2, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert not snap3.in_contact[0]
    snap4 = det.update([True, False, False, False], [7.2, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert snap4.in_contact[0]
    assert not any(snap4.in_contact[1:])

    # Single-tick loss glitch -> remains latched True
    snap5 = det.update([False, False, False, False], [0.0, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert snap5.in_contact[0]
    # Second consecutive tick without contact -> clears to False
    snap6 = det.update([False, False, False, False], [0.0, 0.0, 0.0, 0.0], exp_stance, phases, 0.5, foot_z, dt)
    assert not snap6.in_contact[0]


def test_early_touchdown_late_vs_early_swing() -> None:
    det = _make_detector()
    dt = 0.01
    duty = 0.50
    # Leg 0 in swing (expected_stance=False); legs 1..3 in stance
    exp_stance = [False, True, True, True]
    raised_foot_z = [-0.180, -0.201, -0.201, -0.201]

    # Early swing: leg_phase = 0.70 -> swing_progress = (0.70 - 0.50) / 0.50 = 0.40 < 0.55
    early_phases = [0.70, 0.20, 0.20, 0.20]
    for _ in range(3):
        snap_early = det.update(
            [True, True, True, True],
            [7.5, 7.5, 7.5, 7.5],
            exp_stance,
            early_phases,
            duty,
            raised_foot_z,
            dt,
        )
    assert snap_early.in_contact[0]
    assert not snap_early.early_touchdown[0], "Contact during early swing (< 0.55) must NOT trigger early_touchdown"

    # Late swing: leg_phase = 0.80 -> swing_progress = (0.80 - 0.50) / 0.50 = 0.60 >= 0.55
    late_phases = [0.80, 0.20, 0.20, 0.20]
    snap_late = det.update(
        [True, True, True, True],
        [7.5, 7.5, 7.5, 7.5],
        exp_stance,
        late_phases,
        duty,
        raised_foot_z,
        dt,
    )
    assert snap_late.in_contact[0]
    assert snap_late.early_touchdown[0]
    assert snap_late.contact_z_estimate[0] == pytest.approx(-0.180, abs=1e-9)
    assert not snap_late.late_touchdown[0]


def test_late_touchdown_stepdown_rate_cap_freeze_and_swing_decay() -> None:
    det = _make_detector()
    dt = 0.01
    duty = 0.50
    exp_stance = [True, True, True, True]
    phases = [0.10, 0.10, 0.10, 0.10]
    foot_z = [-0.201] * 4

    # 1. Early stance inside touchdown grace window (stance_progress = 0.05/0.50 = 0.10 < 0.16)
    #    must NOT trigger false late_touchdown.
    grace_snap = det.update([False] * 4, [0.0] * 4, exp_stance, [0.05] * 4, duty, foot_z, dt)
    assert not any(grace_snap.late_touchdown)
    assert grace_snap.z_stepdown_offset[0] == pytest.approx(0.0, abs=1e-9)

    # 2. Missing contact after grace window (stance_progress = 0.20 >= 0.16) extends
    #    z_stepdown_offset at -0.18 m/s (-0.0018 m per 10 ms)
    for k in range(1, 11):
        snap = det.update([False] * 4, [0.0] * 4, exp_stance, phases, duty, foot_z, dt)
        assert snap.late_touchdown[0]
        assert snap.z_stepdown_offset[0] == pytest.approx(-0.18 * dt * k, abs=1e-9)

    # 2. Freeze once contact is established (2 consecutive ticks latch in_contact = True)
    snap_pre = det.update([True, False, False, False], [7.0, 0.0, 0.0, 0.0], exp_stance, phases, duty, foot_z, dt)
    assert not snap_pre.in_contact[0]  # 1st tick of debounce still extending
    frozen_offset = float(snap_pre.z_stepdown_offset[0])

    snap_latch = det.update([True, False, False, False], [7.0, 0.0, 0.0, 0.0], exp_stance, phases, duty, foot_z, dt)
    assert snap_latch.in_contact[0]
    assert not snap_latch.late_touchdown[0]
    assert snap_latch.z_stepdown_offset[0] == pytest.approx(frozen_offset, abs=1e-9)

    # Hold frozen over subsequent stance ticks
    for _ in range(5):
        snap_hold = det.update([True, False, False, False], [7.0, 0.0, 0.0, 0.0], exp_stance, phases, duty, foot_z, dt)
        assert snap_hold.z_stepdown_offset[0] == pytest.approx(frozen_offset, abs=1e-9)

    # 3. Verify strict cap at -0.045 m on leg 1 (which stayed without contact the whole time)
    for _ in range(40):
        snap_cap = det.update([True, False, False, False], [7.0, 0.0, 0.0, 0.0], exp_stance, phases, duty, foot_z, dt)
    assert snap_cap.late_touchdown[1]
    assert snap_cap.z_stepdown_offset[1] == pytest.approx(-0.045, abs=1e-9)
    assert snap_cap.contact_z_estimate[1] == pytest.approx(-0.201 - 0.045, abs=1e-9)

    # 4. Swing phase decays offset cleanly back to 0.0 m
    swing_stance = [False, False, True, True]
    swing_phases = [0.60, 0.60, 0.10, 0.10]
    for _ in range(30):
        snap_sw = det.update([False, False, True, True], [0.0, 0.0, 7.0, 7.0], swing_stance, swing_phases, duty, foot_z, dt)
    assert snap_sw.z_stepdown_offset[0] == pytest.approx(0.0, abs=1e-9)
    assert snap_sw.z_stepdown_offset[1] == pytest.approx(0.0, abs=1e-9)
    assert snap_sw.contact_z_estimate[1] == pytest.approx(-0.201, abs=1e-9)


def test_reflex_disabled_disables_flags_and_decays_offsets_preserving_contact() -> None:
    det = _make_detector()
    dt = 0.01
    duty = 0.50
    foot_z = [-0.185, -0.201, -0.201, -0.201]

    # Build up a step-down offset on leg 1 during stance with reflex_enabled=True
    for _ in range(10):
        det.update([False] * 4, [0.0] * 4, [True] * 4, [0.1] * 4, duty, foot_z, dt, reflex_enabled=True)

    # Now disable reflexes: leg 0 hits ground in late swing, leg 1 has no contact in stance
    for _ in range(25):
        snap = det.update(
            [True, False, True, True],
            [7.5, 0.0, 7.5, 7.5],
            [False, True, True, True],
            [0.85, 0.10, 0.10, 0.10],
            duty,
            foot_z,
            dt,
            reflex_enabled=False,
        )
        assert not np.any(snap.early_touchdown)
        assert not np.any(snap.late_touchdown)

    # Live in_contact telemetry must remain accurate even with reflex_enabled=False
    assert bool(snap.in_contact[0]) is True
    assert bool(snap.in_contact[1]) is False
    assert bool(snap.in_contact[2]) is True
    assert bool(snap.in_contact[3]) is True
    # Offset must have cleanly decayed to 0.0 m
    assert snap.z_stepdown_offset[1] == pytest.approx(0.0, abs=1e-9)
