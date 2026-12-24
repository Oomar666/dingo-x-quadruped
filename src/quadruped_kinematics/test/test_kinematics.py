"""Comprehensive pytest verification suite for `quadruped_kinematics` (Dingo-X Phase 6).

Covers:
  1. Exact nominal standing pose (`H_nom = 0.215 m`, trailing knee `x_knee = -88.6 mm < 0`).
  2. 1,000-point seeded (`seed=42`) Monte Carlo workspace FK(IK(p)) round-trip across all 4 legs.
  3. Analytical vs. central finite-difference 3x3 foot Jacobian across 200 random poses.
  4. Unreachable target graceful clamping (dead-zone, over-extension, collapse, z > 0, ROM, NaN/Inf).
  5. SE(3) Body-Pose incremental transform (neutral, delta-z zero double-counting, R/P/Y & 6-DOF).
  6. Coaxial 28T:32T + planar 4-bar pushrod linkage (500-pt round-trip, gear sign inversion,
     transmission angle bounds, actuation Jacobian FD, and static-stand virtual-work torque balance).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Tuple

import numpy as np
import pytest

from quadruped_kinematics import (
    CANONICAL_JOINTS,
    LEG_NAMES,
    LEG_SIGNS,
    BodyPose,
    FourBarLinkage,
    FourBarParams,
    LegKinematics,
    RobotGeometry,
)

WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
CAD_PARAMS_YAML = WORKSPACE_ROOT / "cad" / "specs" / "dingo_x_cad_params.yaml"


# ---------------------------------------------------------------------------
# Fixtures & Helpers
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def kinematics() -> LegKinematics:
    return LegKinematics(RobotGeometry())


@pytest.fixture(scope="module")
def linkage() -> FourBarLinkage:
    return FourBarLinkage(FourBarParams())


def _sample_reachable_workspace(
    kin: LegKinematics, n_points: int, seed: int = 42
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Deterministically sample reachable `(leg_idx, q_gt, p_hip)` tuples across all 4 legs.

    Every sample lies strictly inside the locked ROM with `z < -0.01 m`, `d > 0.01 m`,
    and sagittal reach strictly inside `[|L3 - L2| + 1e-3, L2 + L3 - 1e-3]`.
    """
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

        # Verify downward sagittal depth d > 0 and foot strictly below hip plane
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


def _assert_q_within_rom(q: np.ndarray, geom: RobotGeometry, tol: float = 1e-12) -> None:
    assert np.all(np.isfinite(q)), f"Non-finite joint vector: {q}"
    assert geom.haa_limits[0] - tol <= q[0] <= geom.haa_limits[1] + tol
    assert geom.hfe_limits[0] - tol <= q[1] <= geom.hfe_limits[1] + tol
    assert geom.kfe_limits[0] - tol <= q[2] <= geom.kfe_limits[1] + tol


# ---------------------------------------------------------------------------
# 1. Contract Constants, YAML Loading & Nominal Standing Pose
# ---------------------------------------------------------------------------


def test_contract_ordering_and_yaml_loading() -> None:
    assert LEG_NAMES == ("fl", "fr", "rl", "rr")
    assert LEG_SIGNS == ((+1, +1), (+1, -1), (-1, +1), (-1, -1))
    assert CANONICAL_JOINTS == (
        "fl_haa_joint",
        "fl_hfe_joint",
        "fl_kfe_joint",
        "fr_haa_joint",
        "fr_hfe_joint",
        "fr_kfe_joint",
        "rl_haa_joint",
        "rl_hfe_joint",
        "rl_kfe_joint",
        "rr_haa_joint",
        "rr_hfe_joint",
        "rr_kfe_joint",
    )

    if CAD_PARAMS_YAML.exists():
        geom = RobotGeometry.from_yaml(CAD_PARAMS_YAML)
        assert math.isclose(geom.l_body_x, 0.2233, abs_tol=1e-9)
        assert math.isclose(geom.w_body_y, 0.1220, abs_tol=1e-9)
        assert math.isclose(geom.l1, 0.0520, abs_tol=1e-9)
        assert math.isclose(geom.l2, 0.1300, abs_tol=1e-9)
        assert math.isclose(geom.l3, 0.1381, abs_tol=1e-9)
        assert math.isclose(geom.r_foot, 0.0140, abs_tol=1e-9)
        assert math.isclose(geom.h_nom, 0.2150, abs_tol=1e-9)

        fb_params = FourBarParams.from_yaml(CAD_PARAMS_YAML)
        assert math.isclose(fb_params.r_crank, 0.044, abs_tol=1e-9)
        assert math.isclose(fb_params.r_bellcrank, 0.038, abs_tol=1e-9)
        assert math.isclose(fb_params.l_rod, 0.138, abs_tol=1e-9)
        assert math.isclose(fb_params.gear_ratio, 32.0 / 28.0, abs_tol=1e-12)
        assert math.isclose(fb_params.rotation_sign, -1.0, abs_tol=1e-12)
        assert math.isclose(fb_params.eta_linkage, 0.90, abs_tol=1e-9)


def test_exact_nominal_standing_pose(kinematics: LegKinematics) -> None:
    q_nom = kinematics.nominal_joint_angles()
    np.testing.assert_allclose(q_nom, [0.0, 0.75024336, -1.44712056], atol=1e-6)
    _assert_q_within_rom(q_nom, kinematics.geometry)

    for leg_idx, (_, y_sign) in enumerate(LEG_SIGNS):
        expected_foot = np.array([0.0, y_sign * 0.052, -0.201], dtype=float)
        p_fk = kinematics.forward_kinematics(q_nom, leg_idx)
        np.testing.assert_allclose(p_fk, expected_foot, atol=1e-12)

        # Trailing knee verification: x_knee = -88.6 mm < 0
        p_knee = kinematics.knee_position(q_nom, leg_idx)
        assert p_knee[0] < 0.0, f"Leg {LEG_NAMES[leg_idx]} knee is not trailing: x={p_knee[0]}"
        assert math.isclose(p_knee[0], -0.088636, abs_tol=1e-4)
        assert math.isclose(p_knee[1], y_sign * 0.052, abs_tol=1e-12)
        assert math.isclose(p_knee[2], -0.095098, abs_tol=1e-4)

        # Round-trip IK on nominal foot center
        q_ik, is_reachable, p_ach = kinematics.inverse_kinematics(expected_foot, leg_idx)
        assert is_reachable is True
        np.testing.assert_allclose(q_ik, q_nom, atol=1e-12)
        np.testing.assert_allclose(p_ach, expected_foot, atol=1e-12)


# ---------------------------------------------------------------------------
# 2. 1,000-Point Seeded Monte Carlo Workspace FK(IK(p)) Round-Trip
# ---------------------------------------------------------------------------


def test_monte_carlo_fk_ik_roundtrip_1000_points(kinematics: LegKinematics) -> None:
    leg_indices, q_gt, p_targets = _sample_reachable_workspace(
        kinematics, n_points=1000, seed=42
    )
    assert set(leg_indices.tolist()) == {0, 1, 2, 3}

    max_pos_err = 0.0
    max_q_err = 0.0
    for i in range(1000):
        leg_idx = int(leg_indices[i])
        p_target = p_targets[i]
        q_ik, is_reachable, p_ach = kinematics.inverse_kinematics(p_target, leg_idx)

        assert is_reachable is True, f"Sample {i} (leg={LEG_NAMES[leg_idx]}) marked unreachable"
        _assert_q_within_rom(q_ik, kinematics.geometry)

        p_fk = kinematics.forward_kinematics(q_ik, leg_idx)
        pos_err = float(np.linalg.norm(p_fk - p_target))
        ach_err = float(np.linalg.norm(p_ach - p_fk))
        q_err = float(np.max(np.abs(q_ik - q_gt[i])))

        assert pos_err < 1e-12, f"Sample {i} FK(IK(p)) error {pos_err:.3e} >= 1e-12 m"
        assert ach_err < 1e-14
        assert q_err < 1e-11, f"Sample {i} joint recovery error {q_err:.3e}"

        max_pos_err = max(max_pos_err, pos_err)
        max_q_err = max(max_q_err, q_err)

    assert max_pos_err < 1e-12
    assert max_q_err < 1e-11


# ---------------------------------------------------------------------------
# 3. Analytical vs. Central Finite-Difference 3x3 Jacobian (200 Random Poses)
# ---------------------------------------------------------------------------


def test_analytical_jacobian_vs_finite_difference_200_poses(
    kinematics: LegKinematics,
) -> None:
    leg_indices, q_samples, _ = _sample_reachable_workspace(
        kinematics, n_points=200, seed=42
    )
    eps = 1e-7
    max_err = 0.0

    for i in range(200):
        leg_idx = int(leg_indices[i])
        q = q_samples[i]
        j_ana = kinematics.jacobian(q, leg_idx)
        assert j_ana.shape == (3, 3)

        j_fd = np.zeros((3, 3), dtype=float)
        for col in range(3):
            dq = np.zeros(3, dtype=float)
            dq[col] = eps
            p_plus = kinematics.forward_kinematics(q + dq, leg_idx)
            p_minus = kinematics.forward_kinematics(q - dq, leg_idx)
            j_fd[:, col] = (p_plus - p_minus) / (2.0 * eps)

        err = float(np.max(np.abs(j_ana - j_fd)))
        assert err < 1e-8, f"Pose {i} Jacobian FD error {err:.3e} >= 1e-8"
        max_err = max(max_err, err)

        # Verify closed-form determinant identity: det(J) = d * L2 * L3 * sin(q3) < 0
        g = kinematics.geometry
        d = g.l2 * math.cos(q[1]) + g.l3 * math.cos(q[1] + q[2])
        det_expected = d * g.l2 * g.l3 * math.sin(q[2])
        assert math.isclose(float(np.linalg.det(j_ana)), det_expected, abs_tol=1e-12)
        assert det_expected < 0.0

    assert max_err < 1e-8


# ---------------------------------------------------------------------------
# 4. Unreachable Target Graceful Clamping & Input Validation
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("leg_idx", [0, 1, 2, 3])
def test_unreachable_targets_graceful_clamping(
    kinematics: LegKinematics, leg_idx: int
) -> None:
    g = kinematics.geometry
    side = LEG_SIGNS[leg_idx][1]
    l1_s = side * g.l1

    unreachable_cases = {
        # Lateral dead-zone inside hip offset (|y| < L1 and y^2 + z^2 < L1^2)
        "deadzone_origin": np.array([0.0, 0.0, 0.0]),
        "deadzone_interior": np.array([0.0, side * 0.020, -0.020]),
        "deadzone_on_y": np.array([0.01, side * 0.030, -0.010]),
        # Over-extension beyond L2 + L3 (0.2681 m)
        "over_extension_down": np.array([0.0, l1_s, -0.45]),
        "over_extension_diag": np.array([0.30, l1_s, -0.30]),
        # Collapsed target inside |L3 - L2| (0.0081 m)
        "collapsed_sagittal": np.array([0.0, l1_s, -0.002]),
        "collapsed_tiny_x": np.array([0.002, l1_s, -0.003]),
        # Foot above hip (z > 0)
        "above_hip_vertical": np.array([0.0, l1_s, +0.10]),
        "above_hip_forward": np.array([0.05, l1_s, +0.04]),
        # ROM limit saturation: HAA
        "rom_haa_positive": np.array([0.0, +0.26, -0.10]),
        "rom_haa_negative": np.array([0.0, -0.26, -0.10]),
        # ROM limit saturation: HFE
        "rom_hfe_lower": np.array([+0.2385, l1_s, -0.0376]),
        "rom_hfe_upper": np.array([-0.2085, l1_s, -0.0741]),
        # ROM limit saturation: KFE
        "rom_kfe_upper_near_straight": np.array([0.0, l1_s, -0.265]),
        "rom_kfe_lower_tight_fold": np.array([+0.0388, l1_s, -0.0358]),
    }

    for case_name, target in unreachable_cases.items():
        q, is_reachable, p_ach = kinematics.inverse_kinematics(
            target, leg_idx, clamp_workspace=True, clamp_limits=True
        )
        assert is_reachable is False, (
            f"Case '{case_name}' on leg {LEG_NAMES[leg_idx]} unexpectedly reachable!"
        )
        _assert_q_within_rom(q, g)
        assert np.all(np.isfinite(p_ach))
        np.testing.assert_allclose(
            p_ach, kinematics.forward_kinematics(q, leg_idx), atol=1e-12
        )

    # Confirm each ROM saturation case actually hits its corresponding bound
    q_hfe_lo, _, _ = kinematics.inverse_kinematics(unreachable_cases["rom_hfe_lower"], leg_idx)
    q_hfe_hi, _, _ = kinematics.inverse_kinematics(unreachable_cases["rom_hfe_upper"], leg_idx)
    q_kfe_hi, _, _ = kinematics.inverse_kinematics(
        unreachable_cases["rom_kfe_upper_near_straight"], leg_idx
    )
    q_kfe_lo, _, _ = kinematics.inverse_kinematics(
        unreachable_cases["rom_kfe_lower_tight_fold"], leg_idx
    )
    assert math.isclose(q_hfe_lo[1], g.hfe_limits[0], abs_tol=1e-9)
    assert math.isclose(q_hfe_hi[1], g.hfe_limits[1], abs_tol=1e-9)
    assert math.isclose(q_kfe_hi[2], g.kfe_limits[1], abs_tol=1e-9)
    assert math.isclose(q_kfe_lo[2], g.kfe_limits[0], abs_tol=1e-9)


def test_non_finite_and_invalid_inputs_raise_value_error(
    kinematics: LegKinematics, linkage: FourBarLinkage
) -> None:
    bad_vecs = [
        [float("nan"), 0.052, -0.201],
        [0.0, float("inf"), -0.201],
        [0.0, 0.052, float("-inf")],
    ]
    for vec in bad_vecs:
        with pytest.raises(ValueError):
            kinematics.inverse_kinematics(vec, leg_idx=0)
        with pytest.raises(ValueError):
            kinematics.forward_kinematics(vec, leg_idx=0)
        with pytest.raises(ValueError):
            kinematics.jacobian(vec, leg_idx=0)
        with pytest.raises(ValueError):
            linkage.joint_to_servo(vec)
        with pytest.raises(ValueError):
            linkage.servo_to_joint(vec)

    with pytest.raises(ValueError):
        kinematics.inverse_kinematics([0.0, 0.052, -0.201], leg_idx=4)
    with pytest.raises(ValueError):
        kinematics.inverse_kinematics([0.0, 0.052, -0.201], leg_idx=-1)
    with pytest.raises(ValueError):
        kinematics.body_pose_to_hip_targets(
            np.zeros((4, 3)), BodyPose(z_height=float("nan"))
        )


# ---------------------------------------------------------------------------
# 5. SE(3) Body-Pose Transform Checks (Zero Double-Counting & R/P/Y Signs)
# ---------------------------------------------------------------------------


def _direct_rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def test_se3_body_pose_neutral_and_incremental_height(kinematics: LegKinematics) -> None:
    nom_feet_body = np.vstack([kinematics.nominal_foot_body(i) for i in range(4)])
    nom_feet_hip = np.vstack([kinematics.nominal_foot_hip(i) for i in range(4)])

    # 1. Neutral default BodyPose() and None -> exact nominal hip targets (dz == 0)
    hip_default = kinematics.body_pose_to_hip_targets(nom_feet_body, BodyPose())
    hip_none = kinematics.body_pose_to_hip_targets(nom_feet_body, None)
    np.testing.assert_allclose(hip_default, nom_feet_hip, atol=1e-14)
    np.testing.assert_allclose(hip_none, nom_feet_hip, atol=1e-14)

    q_12, reachable_4, _ = kinematics.solve_all_legs(nom_feet_body, BodyPose())
    assert np.all(reachable_4)
    q_nom = kinematics.nominal_joint_angles()
    for leg_idx in range(4):
        np.testing.assert_allclose(q_12[3 * leg_idx : 3 * leg_idx + 3], q_nom, atol=1e-12)

    # 2. Incremental height test: z_height = 0.195 m -> dz = -0.020 m -> foot Z shifts +0.020 m
    pose_crouch = BodyPose(z_height=0.195)
    hip_crouch = kinematics.body_pose_to_hip_targets(nom_feet_body, pose_crouch)
    expected_crouch = nom_feet_hip.copy()
    expected_crouch[:, 2] += 0.020  # -0.201 -> -0.181 (proving zero H_nom double-counting)
    np.testing.assert_allclose(hip_crouch, expected_crouch, atol=1e-14)
    np.testing.assert_allclose(hip_crouch[:, 2], -0.181, atol=1e-14)


def test_se3_body_pose_roll_pitch_yaw_and_combined_6dof(kinematics: LegKinematics) -> None:
    nom_feet_body = np.vstack([kinematics.nominal_foot_body(i) for i in range(4)])
    hip_origins = np.vstack([kinematics.hip_origin(i) for i in range(4)])
    h_nom = kinematics.geometry.h_nom

    ten_deg = math.radians(10.0)
    test_poses = [
        ("pure_roll_+10deg", BodyPose(z_height=h_nom, roll=ten_deg)),
        ("pure_pitch_+10deg", BodyPose(z_height=h_nom, pitch=ten_deg)),
        ("pure_yaw_+10deg", BodyPose(z_height=h_nom, yaw=ten_deg)),
        (
            "combined_6dof",
            BodyPose(
                x_offset=0.015,
                y_offset=-0.012,
                z_height=0.190,
                roll=math.radians(-7.5),
                pitch=math.radians(+8.5),
                yaw=math.radians(+11.0),
            ),
        ),
    ]

    for label, pose in test_poses:
        hip_targets = kinematics.body_pose_to_hip_targets(nom_feet_body, pose)
        rot = _direct_rot_zyx(pose.roll, pose.pitch, pose.yaw)
        t_vec = np.array([pose.x_offset, pose.y_offset, pose.z_height - h_nom])

        for leg_idx in range(4):
            expected_body = rot.T @ (nom_feet_body[leg_idx] - t_vec)
            expected_hip = expected_body - hip_origins[leg_idx]
            np.testing.assert_allclose(
                hip_targets[leg_idx],
                expected_hip,
                atol=1e-13,
                err_msg=f"Mismatch on {label}, leg {LEG_NAMES[leg_idx]}",
            )

    # Verify REP-103 physical tilt signs explicitly:
    # +Pitch (nose down): front feet retract (+z), rear feet extend (-z)
    hip_pitch = kinematics.body_pose_to_hip_targets(
        nom_feet_body, BodyPose(z_height=h_nom, pitch=ten_deg)
    )
    assert hip_pitch[0, 2] > -0.201 and hip_pitch[1, 2] > -0.201
    assert hip_pitch[2, 2] < -0.201 and hip_pitch[3, 2] < -0.201

    # +Roll (right side dips): right feet retract (+z), left feet extend (-z)
    hip_roll = kinematics.body_pose_to_hip_targets(
        nom_feet_body, BodyPose(z_height=h_nom, roll=ten_deg)
    )
    assert hip_roll[1, 2] > -0.201 and hip_roll[3, 2] > -0.201
    assert hip_roll[0, 2] < -0.201 and hip_roll[2, 2] < -0.201


# ---------------------------------------------------------------------------
# 6. Coaxial 28T:32T + Planar 4-Bar Linkage Checks (`FourBarLinkage`)
# ---------------------------------------------------------------------------


def test_four_bar_500_point_roundtrip_and_gear_sign_inversion(
    kinematics: LegKinematics, linkage: FourBarLinkage
) -> None:
    rng = np.random.default_rng(42)
    g = kinematics.geometry

    q1s = rng.uniform(g.haa_limits[0], g.haa_limits[1], size=500)
    q2s = rng.uniform(g.hfe_limits[0], g.hfe_limits[1], size=500)
    q3s = rng.uniform(g.kfe_limits[0], g.kfe_limits[1], size=500)

    max_err = 0.0
    for i in range(500):
        q = np.array([q1s[i], q2s[i], q3s[i]], dtype=float)
        th_srv = linkage.joint_to_servo(q)
        q_rec = linkage.servo_to_joint(th_srv)
        err = float(np.max(np.abs(q_rec - q)))
        assert err < 1e-12, f"4-bar round-trip error {err:.3e} >= 1e-12 rad at q={q}"
        max_err = max(max_err, err)

    assert max_err < 1e-12

    # External gear sign inversion: rotation_sign = -1.0, i_gear = 32/28 => d(theta_srv3)/dq3 < 0
    assert math.isclose(linkage.params.rotation_sign, -1.0, abs_tol=1e-12)
    assert math.isclose(linkage.params.gear_ratio, 32.0 / 28.0, abs_tol=1e-12)
    q3_sweep = np.linspace(g.kfe_limits[0], g.kfe_limits[1], 101)
    th3_sweep = np.array(
        [linkage.joint_to_servo([0.0, 0.7503, float(q3)])[2] for q3 in q3_sweep]
    )
    assert np.all(np.diff(th3_sweep) < 0.0), "External 28T:32T gear must invert d(theta_srv3)/dq3 < 0"


def test_four_bar_transmission_angle_across_kfe_rom(
    kinematics: LegKinematics, linkage: FourBarLinkage
) -> None:
    g = kinematics.geometry
    q3_grid = np.linspace(g.kfe_limits[0], g.kfe_limits[1], 201)
    gammas_deg = np.array([math.degrees(linkage.transmission_angle(float(q3))) for q3 in q3_grid])

    assert float(np.min(gammas_deg)) >= 35.0, (
        f"Minimum transmission angle {np.min(gammas_deg):.2f} deg < 35 deg"
    )
    assert float(np.max(gammas_deg)) <= 145.0, (
        f"Maximum transmission angle {np.max(gammas_deg):.2f} deg > 145 deg"
    )

    q_nom = kinematics.nominal_joint_angles()
    gamma_nom_deg = math.degrees(linkage.transmission_angle(float(q_nom[2])))
    assert math.isclose(gamma_nom_deg, 93.23, abs_tol=0.5)


def test_four_bar_actuation_jacobian_vs_finite_difference(
    kinematics: LegKinematics, linkage: FourBarLinkage
) -> None:
    rng = np.random.default_rng(123)
    g = kinematics.geometry
    eps = 1e-7
    max_err = 0.0

    for _ in range(100):
        q = np.array(
            [
                rng.uniform(g.haa_limits[0], g.haa_limits[1]),
                rng.uniform(g.hfe_limits[0], g.hfe_limits[1]),
                rng.uniform(g.kfe_limits[0] + 1e-4, g.kfe_limits[1] - 1e-4),
            ],
            dtype=float,
        )
        j_act = linkage.actuation_jacobian(q)
        assert j_act.shape == (3, 3)
        assert j_act[2, 2] < 0.0

        j_fd = np.zeros((3, 3), dtype=float)
        for col in range(3):
            dq = np.zeros(3, dtype=float)
            dq[col] = eps
            j_fd[:, col] = (
                linkage.joint_to_servo(q + dq) - linkage.joint_to_servo(q - dq)
            ) / (2.0 * eps)

        err = float(np.max(np.abs(j_act - j_fd)))
        assert err < 1e-8, f"Actuation Jacobian FD mismatch {err:.3e} >= 1e-8"
        max_err = max(max_err, err)

    assert max_err < 1e-8


def test_four_bar_virtual_work_torque_balance_at_static_stand(
    kinematics: LegKinematics, linkage: FourBarLinkage
) -> None:
    """Verify virtual-work torque balance at static stand (m_design = 3.20 kg, F_z = W/4)."""
    q_nom = kinematics.nominal_joint_angles()
    j_leg = kinematics.jacobian(q_nom, leg_idx=0)
    f_grf_stand = np.array([0.0, 0.0, 0.25 * 3.20 * 9.81], dtype=float)
    tau_joint = -j_leg.T @ f_grf_stand

    # 1. Exact serial joint torques at static stand: x_foot = 0 => tau_HFE = 0, tau_KFE ≈ +0.6956 N*m
    assert abs(tau_joint[1]) < 1e-12
    assert math.isclose(abs(tau_joint[2]), 0.6956, abs_tol=0.002)

    # Ideal 1:1 parallelogram reference (Phase 2 baseline): |S_HFE| ≈ 0.696 N*m, |S_KFE| ≈ 0.773 N*m
    s_hfe_ideal = abs(tau_joint[1] - tau_joint[2])
    s_kfe_ideal = abs(tau_joint[2]) / linkage.params.eta_linkage
    assert math.isclose(s_hfe_ideal, 0.696, abs_tol=0.005)
    assert math.isclose(s_kfe_ideal, 0.773, abs_tol=0.005)

    # 2. Exact nonlinear 28T:32T + 4-bar virtual-work power identity (lossless):
    #    tau_srv_lossless^T @ (J_act @ dq) == tau_joint^T @ dq for arbitrary virtual dq
    j_act = linkage.actuation_jacobian(q_nom)
    tau_srv = linkage.joint_torque_to_servo_torque(q_nom, tau_joint)
    tau_srv_lossless = tau_srv.copy()
    tau_srv_lossless[2] *= linkage.params.eta_linkage

    rng = np.random.default_rng(7)
    for _ in range(20):
        dq = rng.normal(size=3)
        dtheta = j_act @ dq
        work_joint = float(np.dot(tau_joint, dq))
        work_servo = float(np.dot(tau_srv_lossless, dtheta))
        assert math.isclose(work_servo, work_joint, abs_tol=1e-13)

    # 3. Verify exact 4-bar servo shaft torque magnitudes match Phase 2/3 contract
    m_nom = linkage.dtheta_rel_dq3(float(q_nom[2]))
    ma_tot_nom = linkage.params.gear_ratio * m_nom
    assert math.isclose(ma_tot_nom, 1.0132, abs_tol=0.005)
    # HFE reacts KFE pushrod reaction (-tau_3 / m_nom); KFE benefits from MA_total = 1.0132
    assert math.isclose(abs(tau_srv[0]), 0.4081, abs_tol=0.005)
    assert math.isclose(abs(tau_srv[1]), s_hfe_ideal / m_nom, abs_tol=1e-6)
    assert math.isclose(abs(tau_srv[2]), s_kfe_ideal / ma_tot_nom, abs_tol=1e-6)
    # KFE shaft torque (0.763 N*m) agrees closely with ideal 1:1 baseline (0.773 N*m)
    assert math.isclose(abs(tau_srv[2]), 0.773, rel_tol=0.02)
