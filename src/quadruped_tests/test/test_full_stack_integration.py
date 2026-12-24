"""End-to-end deterministic cross-package integration tests for Dingo-X (Phase 11).

Zero Gazebo / zero ROS runtime dependency — runs in < 2 s and validates:
  1. Single-Source-of-Truth parameter & geometry contract lock against
     `quadruped_bringup/config/dingo_x_params.yaml`.
  2. Full closed-loop pipeline (`GaitGenerator` -> `ContactDetector` ->
     `ImuAttitudeFilter` -> `BalanceController` -> `LegKinematics` +
     `compute_support_polygon`) across STAND, CRAWL, TROT, 12 deg ramp,
     10 deg cross-slope, early/late touchdown reflexes, and MODE_ESTOP.
  3. Quantitative benchmarking KPI engine (`quadruped_tests.metrics`).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

# Allow direct invocation via `python3 -m pytest src/quadruped_tests/test/...`
# even before `colcon build` / `source install/setup.bash`.
_WS_SRC = Path(__file__).resolve().parents[2]
for _pkg in (
    "quadruped_kinematics",
    "quadruped_gait_controller",
    "quadruped_state_estimation",
    "quadruped_balance_controller",
    "quadruped_contact_monitor",
    "quadruped_tests",
):
    _pkg_root = str(_WS_SRC / _pkg)
    if _pkg_root not in sys.path:
        sys.path.insert(0, _pkg_root)

from quadruped_balance_controller.balance_pid import (  # noqa: E402
    BalanceController,
    BalancePidConfig,
)
from quadruped_balance_controller.support_polygon import (  # noqa: E402
    compute_support_polygon,
)
from quadruped_contact_monitor.contact_detector import (  # noqa: E402
    ContactConfig,
    ContactDetector,
)
from quadruped_gait_controller.gait_generator import (  # noqa: E402
    GaitCommand,
    GaitConfig,
    GaitGenerator,
    GaitMode,
)
from quadruped_kinematics.four_bar_kinematics import (  # noqa: E402
    FourBarLinkage,
    FourBarParams,
)
from quadruped_kinematics.leg_kinematics import (  # noqa: E402
    CANONICAL_JOINTS,
    BodyPose,
    LegKinematics,
    RobotGeometry,
)
from quadruped_state_estimation.imu_filter import (  # noqa: E402
    ImuAttitudeFilter,
    ImuFilterConfig,
    gravity_body_vector,
)
from quadruped_tests.metrics import (  # noqa: E402
    compute_attitude_metrics,
    compute_effort_proxy,
    compute_foot_placement_metrics,
    compute_joint_tracking_metrics,
    compute_locomotion_metrics,
    compute_reduction_pct,
    compute_settling_time,
)

PARAMS_YAML = _WS_SRC / "quadruped_bringup" / "config" / "dingo_x_params.yaml"


@pytest.fixture(scope="module")
def master_params() -> dict:
    assert PARAMS_YAML.is_file(), f"Missing master parameter YAML: {PARAMS_YAML}"
    with open(PARAMS_YAML, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    return data["/**"]["ros__parameters"]


# =============================================================================
# 1. Parameter & Geometry Contract Lock
# =============================================================================


class TestParameterContractLock:
    """Verify Single-Source-of-Truth lock between dingo_x_params.yaml and all packages."""

    def test_robot_geometry_and_rom_lock(self, master_params: dict) -> None:
        robot = master_params["robot"]
        geom = RobotGeometry()
        kin = LegKinematics(geom)

        assert geom.l_body_x == pytest.approx(robot["l_body_x"], abs=1e-9)
        assert geom.w_body_y == pytest.approx(robot["w_body_y"], abs=1e-9)
        assert geom.l1 == pytest.approx(robot["l1"], abs=1e-9)
        assert geom.l2 == pytest.approx(robot["l2"], abs=1e-9)
        assert geom.l3 == pytest.approx(robot["l3"], abs=1e-9)
        assert geom.r_foot == pytest.approx(robot["r_foot"], abs=1e-9)
        assert geom.h_nom == pytest.approx(robot["h_nom"], abs=1e-9)
        assert geom.h_crouch == pytest.approx(robot["h_crouch"], abs=1e-9)

        assert tuple(robot["joint_names"]) == CANONICAL_JOINTS
        assert list(geom.haa_limits) == pytest.approx(robot["joint_limits"]["haa"], abs=1e-9)
        assert list(geom.hfe_limits) == pytest.approx(robot["joint_limits"]["hfe"], abs=1e-9)
        assert list(geom.kfe_limits) == pytest.approx(robot["joint_limits"]["kfe"], abs=1e-9)
        assert geom.effort_limit == pytest.approx(robot["actuator"]["effort_limit_nm"], abs=1e-9)
        assert geom.velocity_limit == pytest.approx(
            robot["actuator"]["velocity_limit_rads"], abs=1e-9
        )

        # Analytical nominal standing pose must match locked trailing-knee q_nom
        q_nom_analytical = kin.nominal_joint_angles()
        np.testing.assert_allclose(q_nom_analytical, robot["q_nom"], atol=1e-3)
        assert q_nom_analytical[1] > 0.0  # Trailing knee: HFE > 0
        assert q_nom_analytical[2] < 0.0  # Trailing knee: KFE < 0

    def test_four_bar_linkage_contract_lock(self, master_params: dict) -> None:
        fb_yaml = master_params["robot"]["four_bar"]
        fb_params = FourBarParams()
        linkage = FourBarLinkage(fb_params)

        assert fb_params.l2 == pytest.approx(master_params["robot"]["l2"], abs=1e-9)
        assert fb_params.r_crank == pytest.approx(fb_yaml["r_crank_m"], abs=1e-9)
        assert fb_params.r_bellcrank == pytest.approx(fb_yaml["r_bellcrank_m"], abs=1e-9)
        assert fb_params.l_rod == pytest.approx(fb_yaml["l_rod_m"], abs=1e-9)
        assert fb_params.phi_bell_rad == pytest.approx(fb_yaml["phi_bell_rad"], abs=1e-5)
        assert fb_params.gear_ratio == pytest.approx(fb_yaml["i_gear"], abs=1e-9)
        assert fb_params.rotation_sign == pytest.approx(fb_yaml["rotation_sign"], abs=1e-9)
        assert fb_params.eta_linkage == pytest.approx(fb_yaml["mechanical_efficiency"], abs=1e-9)
        assert fb_params.branch == int(fb_yaml["assembly_branch"])

        q_nom = np.asarray(master_params["robot"]["q_nom"], dtype=float)
        theta_srv = linkage.joint_to_servo(q_nom)
        q_roundtrip = linkage.servo_to_joint(theta_srv)
        np.testing.assert_allclose(q_roundtrip, q_nom, atol=1e-9)
        assert math.degrees(linkage.transmission_angle(float(q_nom[2]))) > 25.0

    def test_gait_config_contract_lock(self, master_params: dict) -> None:
        robot = master_params["robot"]
        gait_yaml = master_params["gait"]
        cfg = GaitConfig()

        assert cfg.l_body_x == pytest.approx(robot["l_body_x"], abs=1e-9)
        assert cfg.w_body_y == pytest.approx(robot["w_body_y"], abs=1e-9)
        assert cfg.l1 == pytest.approx(robot["l1"], abs=1e-9)
        assert cfg.h_nom == pytest.approx(robot["h_nom"], abs=1e-9)
        assert cfg.h_crouch == pytest.approx(robot["h_crouch"], abs=1e-9)
        assert cfg.r_foot == pytest.approx(robot["r_foot"], abs=1e-9)

        assert cfg.trot_freq_hz == pytest.approx(gait_yaml["trot"]["frequency_hz"], abs=1e-9)
        assert cfg.trot_duty_factor == pytest.approx(gait_yaml["trot"]["duty_factor"], abs=1e-9)
        assert cfg.trot_max_stride_m == pytest.approx(gait_yaml["trot"]["max_stride_m"], abs=1e-9)
        assert cfg.trot_step_height_m == pytest.approx(
            gait_yaml["trot"]["step_height_m"], abs=1e-9
        )

        assert cfg.crawl_freq_hz == pytest.approx(gait_yaml["crawl"]["frequency_hz"], abs=1e-9)
        assert cfg.crawl_duty_factor == pytest.approx(gait_yaml["crawl"]["duty_factor"], abs=1e-9)
        assert cfg.crawl_max_stride_m == pytest.approx(
            gait_yaml["crawl"]["max_stride_m"], abs=1e-9
        )
        assert cfg.crawl_step_height_m == pytest.approx(
            gait_yaml["crawl"]["step_height_m"], abs=1e-9
        )

    def test_imu_balance_and_contact_contract_lock(self, master_params: dict) -> None:
        imu_yaml = master_params["imu_filter"]
        imu_cfg = ImuFilterConfig()
        assert imu_cfg.alpha == pytest.approx(imu_yaml["alpha"], abs=1e-9)
        assert imu_cfg.accel_gate_min_g == pytest.approx(imu_yaml["accel_gate_min_g"], abs=1e-9)
        assert imu_cfg.accel_gate_max_g == pytest.approx(imu_yaml["accel_gate_max_g"], abs=1e-9)
        assert imu_cfg.max_accel_fusion_gyro_rads == pytest.approx(
            imu_yaml["max_accel_fusion_gyro_rads"], abs=1e-9
        )
        assert imu_cfg.bias_learning_rate == pytest.approx(
            imu_yaml["bias_learning_rate"], abs=1e-9
        )

        bal_yaml = master_params["balance_pid"]
        bal_cfg = BalancePidConfig()
        assert bal_cfg.roll.kp == pytest.approx(bal_yaml["roll_kp"], abs=1e-9)
        assert bal_cfg.roll.ki == pytest.approx(bal_yaml["roll_ki"], abs=1e-9)
        assert bal_cfg.roll.kd == pytest.approx(bal_yaml["roll_kd"], abs=1e-9)
        assert bal_cfg.pitch.kp == pytest.approx(bal_yaml["pitch_kp"], abs=1e-9)
        assert bal_cfg.pitch.ki == pytest.approx(bal_yaml["pitch_ki"], abs=1e-9)
        assert bal_cfg.pitch.kd == pytest.approx(bal_yaml["pitch_kd"], abs=1e-9)
        assert bal_cfg.roll.deriv_lpf_hz == pytest.approx(bal_yaml["deriv_lpf_hz"], abs=1e-9)
        assert bal_cfg.roll.max_corr_rad == pytest.approx(bal_yaml["max_corr_rad"], abs=1e-9)
        assert bal_cfg.roll.anti_windup_limit == pytest.approx(
            bal_yaml["anti_windup_limit"], abs=1e-9
        )

        cm_yaml = master_params["contact_monitor"]
        cm_cfg = ContactConfig()
        assert cm_cfg.force_threshold_n == pytest.approx(cm_yaml["force_threshold_n"], abs=1e-9)
        assert cm_cfg.debounce_cycles == int(cm_yaml["debounce_cycles"])
        assert cm_cfg.early_phase_min == pytest.approx(cm_yaml["early_phase_min"], abs=1e-9)
        assert cm_cfg.late_phase_min == pytest.approx(cm_yaml["late_phase_min"], abs=1e-9)
        assert cm_cfg.late_phase_max == pytest.approx(cm_yaml["late_phase_max"], abs=1e-9)
        assert cm_cfg.z_nom == pytest.approx(GaitConfig().z_nom, abs=1e-9)

        # Verify ContactConfig accepts YAML runtime overrides cleanly
        cm_yaml_cfg = ContactConfig(
            force_threshold_n=float(cm_yaml["force_threshold_n"]),
            debounce_cycles=int(cm_yaml["debounce_cycles"]),
            early_phase_min=float(cm_yaml["early_phase_min"]),
            late_phase_min=float(cm_yaml["late_phase_min"]),
            late_phase_max=float(cm_yaml["late_phase_max"]),
            max_stepdown_m=float(cm_yaml["max_stepdown_m"]),
            stepdown_rate_mps=float(cm_yaml["stepdown_rate_mps"]),
            z_nom=GaitConfig().z_nom,
        )
        assert cm_yaml_cfg.max_stepdown_m == pytest.approx(0.025, abs=1e-9)
        assert cm_yaml_cfg.stepdown_rate_mps == pytest.approx(0.10, abs=1e-9)


# =============================================================================
# 2. Full Closed-Loop Pipeline Integration Tests
# =============================================================================


def _solve_ik_and_verify_fk(
    kin: LegKinematics,
    foot_positions_body: np.ndarray,
    body_pose: BodyPose,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Run body_pose_to_hip_targets -> inverse_kinematics -> forward_kinematics."""
    hip_targets = kin.body_pose_to_hip_targets(foot_positions_body, body_pose=body_pose)
    q_12 = np.empty(12, dtype=float)
    reachable = np.empty(4, dtype=bool)
    fk_hip = np.empty((4, 3), dtype=float)
    for leg_idx in range(4):
        q_leg, ok, _ = kin.inverse_kinematics(hip_targets[leg_idx], leg_idx=leg_idx)
        q_12[3 * leg_idx : 3 * leg_idx + 3] = q_leg
        reachable[leg_idx] = ok
        fk_hip[leg_idx] = kin.forward_kinematics(q_leg, leg_idx=leg_idx)
    return q_12, reachable, hip_targets, fk_hip


class TestFullStackClosedLoop:
    """Deterministic closed-loop smoke tests spanning all 5 control/estimation packages."""

    def test_stand_mode_pipeline(self) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        detector = ContactDetector()
        imu = ImuAttitudeFilter()
        balance = BalanceController(enabled=True)

        dt = 0.01
        q_nom = kin.nominal_joint_angles()
        for _ in range(50):
            gait_out = gait.step(dt, GaitCommand())
            imu_est = imu.update(gravity_body_vector(0.0, 0.0), [0.0, 0.0, 0.0], dt)
            bal_out = balance.update(imu_est.roll, imu_est.pitch, dt)
            pose = BodyPose(
                z_height=kin.geometry.h_nom,
                roll=bal_out.roll_cmd,
                pitch=bal_out.pitch_cmd,
            )
            q_12, reachable, hip_tgt, fk_hip = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, pose
            )
            snap = detector.update(
                raw_contact_4=[True, True, True, True],
                normal_force_4=[7.2, 7.2, 7.2, 7.2],
                expected_stance_4=gait_out.in_stance,
                leg_phase_4=gait_out.leg_phase,
                duty_factor=gait_out.duty_factor,
                foot_z_body_4=gait_out.foot_positions_body[:, 2],
                dt=dt,
            )
            poly = compute_support_polygon(
                gait_out.foot_positions_body,
                gait_out.in_stance,
                roll_rad=imu_est.roll,
                pitch_rad=imu_est.pitch,
            )

            assert np.all(reachable)
            np.testing.assert_allclose(fk_hip, hip_tgt, atol=1e-6)
            for leg_idx in range(4):
                np.testing.assert_allclose(q_12[3 * leg_idx : 3 * leg_idx + 3], q_nom, atol=1e-6)
            assert abs(bal_out.roll_cmd) < 1e-6
            assert abs(bal_out.pitch_cmd) < 1e-6
            assert poly.is_statically_stable
            assert poly.stability_margin_m > 0.05

        assert np.all(snap.in_contact)
        assert not np.any(snap.early_touchdown)
        assert not np.any(snap.late_touchdown)

    def test_crawl_mode_pipeline_and_static_stability(self) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        ok, _ = gait.set_mode(GaitMode.CRAWL)
        assert ok

        dt = 0.01
        cmd = GaitCommand(vx=0.06, vy=0.0, wz=0.0)
        # Run through blend + >1 full crawl cycle (~2.0 s)
        min_margin_m = math.inf
        saw_single_swing = False
        target_hist = []
        fk_hist = []

        for _ in range(220):
            gait_out = gait.step(dt, cmd)
            stance_count = int(np.sum(gait_out.in_stance))
            assert stance_count >= 3, "CRAWL must never lift more than 1 leg at a time"
            if stance_count == 3:
                saw_single_swing = True

            pose = BodyPose(z_height=kin.geometry.h_nom)
            _, reachable, hip_tgt, fk_hip = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, pose
            )
            assert np.all(reachable), "All CRAWL foot targets must be reachable within ROM"
            target_hist.append(hip_tgt)
            fk_hist.append(fk_hip)

            poly = compute_support_polygon(gait_out.foot_positions_body, gait_out.in_stance)
            assert poly.is_statically_stable
            min_margin_m = min(min_margin_m, poly.stability_margin_m)

        assert saw_single_swing
        assert min_margin_m > 0.010  # > 10 mm static stability margin on every tick
        foot_kpi = compute_foot_placement_metrics(np.asarray(target_hist), np.asarray(fk_hist))
        assert foot_kpi["rmse_3d_mm"] < 1e-3

    def test_trot_mode_pipeline_and_imu_accel_gating(self) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        imu = ImuAttitudeFilter()
        balance = BalanceController(enabled=True)

        ok, _ = gait.set_mode(GaitMode.TROT)
        assert ok

        dt = 0.01
        cmd = GaitCommand(vx=0.15, vy=0.0, wz=0.30)
        saw_diagonal_pair = False
        saw_gated_spike = False

        # Initialize IMU on flat ground
        imu.update(gravity_body_vector(0.0, 0.0), [0.0, 0.0, 0.0], dt)

        for step_idx in range(180):
            gait_out = gait.step(dt, cmd)
            # Verify diagonal pairing once blend finishes
            if step_idx > 40:
                assert bool(gait_out.in_stance[0]) == bool(gait_out.in_stance[3])
                assert bool(gait_out.in_stance[1]) == bool(gait_out.in_stance[2])
                if int(np.sum(gait_out.in_stance)) == 2:
                    saw_diagonal_pair = True

            # Inject periodic 1.35 g foot-impact acceleration spike during trot
            accel = gravity_body_vector(0.0, 0.0)
            if 60 <= step_idx <= 70:
                accel = accel + np.array([2.5, 0.0, 3.0], dtype=float)
            imu_est = imu.update(accel, [0.0, 0.0, 0.0], dt)
            if 60 <= step_idx <= 70:
                assert imu_est.accel_gated
                saw_gated_spike = True

            assert abs(math.degrees(imu_est.roll)) < 1.0
            assert abs(math.degrees(imu_est.pitch)) < 1.0

            bal_out = balance.update(imu_est.roll, imu_est.pitch, dt)
            pose = BodyPose(
                z_height=kin.geometry.h_nom,
                roll=bal_out.roll_cmd,
                pitch=bal_out.pitch_cmd,
            )
            _, reachable, hip_tgt, fk_hip = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, pose
            )
            assert np.all(reachable)
            np.testing.assert_allclose(fk_hip, hip_tgt, atol=1e-6)

        assert saw_diagonal_pair
        assert saw_gated_spike

    @pytest.mark.parametrize("ramp_deg", [12.0, -12.0])
    def test_pitch_ramp_12deg_closed_loop_leveling(self, ramp_deg: float) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        imu_on = ImuAttitudeFilter(ImuFilterConfig(alpha=0.90))
        balance_on = BalanceController(enabled=True)

        dt = 0.01
        tau_plant = 0.04  # Realistic servo/chassis attitude bandwidth
        ramp_rad = math.radians(ramp_deg)
        n_steps = 300
        t_s = np.arange(n_steps, dtype=float) * dt
        pitch_off_deg = np.full(n_steps, ramp_deg, dtype=float)
        pitch_on_deg = np.empty(n_steps, dtype=float)
        roll_on_deg = np.empty(n_steps, dtype=float)

        pitch_cmd = 0.0
        pitch_world = ramp_rad
        for k in range(n_steps):
            gait_out = gait.step(dt, GaitCommand())
            target_pitch = ramp_rad + pitch_cmd
            pitch_rate = (target_pitch - pitch_world) / tau_plant if k > 0 else 0.0
            pitch_world += pitch_rate * dt

            imu_est = imu_on.update(
                gravity_body_vector(0.0, pitch_world),
                [0.0, pitch_rate, 0.0],
                dt,
            )
            bal_out = balance_on.update(
                roll_meas=imu_est.roll,
                pitch_meas=imu_est.pitch,
                dt=dt,
                roll_rate=float(imu_est.angular_velocity[0]),
                pitch_rate=float(imu_est.angular_velocity[1]),
            )
            pitch_cmd = bal_out.pitch_cmd
            pitch_on_deg[k] = math.degrees(pitch_world)
            roll_on_deg[k] = 0.0

            pose = BodyPose(
                z_height=kin.geometry.h_nom,
                roll=bal_out.roll_cmd,
                pitch=bal_out.pitch_cmd,
            )
            _, reachable, hip_tgt, fk_hip = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, pose
            )
            assert np.all(reachable), f"Leg unreachable at step {k} on {ramp_deg} deg ramp"
            np.testing.assert_allclose(fk_hip, hip_tgt, atol=1e-6)

        assert abs(pitch_on_deg[-1]) < 0.5
        kpi_off = compute_attitude_metrics(t_s, np.zeros(n_steps), pitch_off_deg, t_start_s=1.0)
        kpi_on = compute_attitude_metrics(t_s, roll_on_deg, pitch_on_deg, t_start_s=1.0)
        reduction_pct = compute_reduction_pct(kpi_off["pitch_rmse_deg"], kpi_on["pitch_rmse_deg"])
        assert reduction_pct > 85.0

    @pytest.mark.parametrize("slope_deg", [10.0, -10.0])
    def test_roll_cross_slope_10deg_closed_loop_leveling(self, slope_deg: float) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        imu_on = ImuAttitudeFilter(ImuFilterConfig(alpha=0.90))
        balance_on = BalanceController(enabled=True)

        dt = 0.01
        tau_plant = 0.04  # Realistic servo/chassis attitude bandwidth
        slope_rad = math.radians(slope_deg)
        n_steps = 300
        t_s = np.arange(n_steps, dtype=float) * dt
        roll_off_deg = np.full(n_steps, slope_deg, dtype=float)
        roll_on_deg = np.empty(n_steps, dtype=float)
        pitch_on_deg = np.empty(n_steps, dtype=float)

        roll_cmd = 0.0
        roll_world = slope_rad
        for k in range(n_steps):
            gait_out = gait.step(dt, GaitCommand())
            target_roll = slope_rad + roll_cmd
            roll_rate = (target_roll - roll_world) / tau_plant if k > 0 else 0.0
            roll_world += roll_rate * dt

            imu_est = imu_on.update(
                gravity_body_vector(roll_world, 0.0),
                [roll_rate, 0.0, 0.0],
                dt,
            )
            bal_out = balance_on.update(
                roll_meas=imu_est.roll,
                pitch_meas=imu_est.pitch,
                dt=dt,
                roll_rate=float(imu_est.angular_velocity[0]),
                pitch_rate=float(imu_est.angular_velocity[1]),
            )
            roll_cmd = bal_out.roll_cmd
            roll_on_deg[k] = math.degrees(roll_world)
            pitch_on_deg[k] = 0.0

            pose = BodyPose(
                z_height=kin.geometry.h_nom,
                roll=bal_out.roll_cmd,
                pitch=bal_out.pitch_cmd,
            )
            _, reachable, hip_tgt, fk_hip = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, pose
            )
            assert np.all(reachable), f"Leg unreachable at step {k} on {slope_deg} deg slope"
            np.testing.assert_allclose(fk_hip, hip_tgt, atol=1e-6)

        assert abs(roll_on_deg[-1]) < 0.5
        kpi_off = compute_attitude_metrics(t_s, roll_off_deg, np.zeros(n_steps), t_start_s=1.0)
        kpi_on = compute_attitude_metrics(t_s, roll_on_deg, pitch_on_deg, t_start_s=1.0)
        reduction_pct = compute_reduction_pct(kpi_off["roll_rmse_deg"], kpi_on["roll_rmse_deg"])
        assert reduction_pct > 85.0

    def test_early_and_late_touchdown_contact_reflexes(self) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        detector = ContactDetector(ContactConfig(max_stepdown_m=0.025, stepdown_rate_mps=0.10))

        dt = 0.01
        ok, _ = gait.set_mode(GaitMode.TROT)
        assert ok

        # 1. Early-touchdown reflex: inject contact on FL during late swing (progress >= 0.55)
        saw_early_td_arrest = False
        snap = None
        for _ in range(140):
            contact_in = {"early_touchdown": snap.early_touchdown} if snap is not None else None
            z_ov = snap.z_stepdown_offset if snap is not None else None
            gait_out = gait.step(
                dt,
                GaitCommand(vx=0.10),
                contact_state=contact_in,
                z_reflex_override=z_ov,
            )
            raw_contact = gait_out.in_stance.copy()
            forces = np.where(raw_contact, 7.2, 0.0)

            # Force premature obstacle hit on FL during late swing
            if not gait_out.in_stance[0]:
                sw_prog = (gait_out.leg_phase[0] - gait_out.duty_factor) / (
                    1.0 - gait_out.duty_factor
                )
                if sw_prog >= 0.60:
                    raw_contact[0] = True
                    forces[0] = 5.0

            snap = detector.update(
                raw_contact_4=raw_contact,
                normal_force_4=forces,
                expected_stance_4=gait_out.in_stance,
                leg_phase_4=gait_out.leg_phase,
                duty_factor=gait_out.duty_factor,
                foot_z_body_4=gait_out.foot_positions_body[:, 2],
                dt=dt,
            )
            if snap.early_touchdown[0]:
                saw_early_td_arrest = True

            _, reachable, _, _ = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, BodyPose(z_height=kin.geometry.h_nom)
            )
            assert np.all(reachable)

        assert saw_early_td_arrest

        # 2. Late-touchdown / step-down reflex: drop contact on FR during mid-stance
        detector.reset()
        gait_late = GaitGenerator()
        gait_late.set_mode(GaitMode.CRAWL)
        saw_late_td = False
        min_fr_offset = 0.0
        snap_late = None

        for _ in range(200):
            z_ov = snap_late.z_stepdown_offset if snap_late is not None else None
            gait_out = gait_late.step(dt, GaitCommand(vx=0.05), z_reflex_override=z_ov)
            raw_contact = gait_out.in_stance.copy()
            forces = np.where(raw_contact, 7.2, 0.0)
            # Simulate hole under FR (index 1) during stance
            raw_contact[1] = False
            forces[1] = 0.0

            snap_late = detector.update(
                raw_contact_4=raw_contact,
                normal_force_4=forces,
                expected_stance_4=gait_out.in_stance,
                leg_phase_4=gait_out.leg_phase,
                duty_factor=gait_out.duty_factor,
                foot_z_body_4=gait_out.foot_positions_body[:, 2],
                dt=dt,
            )
            if snap_late.late_touchdown[1]:
                saw_late_td = True
            min_fr_offset = min(min_fr_offset, float(snap_late.z_stepdown_offset[1]))

            _, reachable, _, _ = _solve_ik_and_verify_fk(
                kin, gait_out.foot_positions_body, BodyPose(z_height=kin.geometry.h_nom)
            )
            assert np.all(reachable)

        assert saw_late_td
        assert min_fr_offset < -0.005
        assert min_fr_offset >= -detector.config.max_stepdown_m - 1e-9

    def test_estop_safety_hold_and_recovery(self) -> None:
        kin = LegKinematics()
        gait = GaitGenerator()
        dt = 0.01

        gait.set_mode(GaitMode.TROT)
        for _ in range(60):
            gait.step(dt, GaitCommand(vx=0.18, wz=0.4))

        # Trigger E-STOP mid-trot
        ok, _ = gait.set_mode(GaitMode.ESTOP)
        assert ok
        assert gait.mode == GaitMode.ESTOP

        frozen_out = gait.step(dt, GaitCommand(vx=0.25, vy=0.1, wz=0.5))
        frozen_q, frozen_reach, _, _ = _solve_ik_and_verify_fk(
            kin, frozen_out.foot_positions_body, BodyPose(z_height=kin.geometry.h_nom)
        )
        assert np.all(frozen_reach)

        # Verify zero motion on subsequent ticks & mode-change rejection
        for _ in range(30):
            next_out = gait.step(dt, GaitCommand(vx=0.30, wz=-0.5))
            next_q, _, _, _ = _solve_ik_and_verify_fk(
                kin, next_out.foot_positions_body, BodyPose(z_height=kin.geometry.h_nom)
            )
            np.testing.assert_allclose(next_out.foot_positions_body, frozen_out.foot_positions_body)
            np.testing.assert_allclose(next_q, frozen_q)

        rejected, _ = gait.set_mode(GaitMode.TROT)
        assert not rejected
        assert gait.mode == GaitMode.ESTOP

        # Clear E-STOP -> smooth return to STAND nominal pose
        cleared, _ = gait.set_estop(False)
        assert cleared
        assert gait.mode == GaitMode.STAND
        for _ in range(50):
            rec_out = gait.step(dt, GaitCommand())
        np.testing.assert_allclose(rec_out.foot_positions_body, gait.nominal_feet_body, atol=1e-6)


# =============================================================================
# 3. Metrics KPI Engine Verification
# =============================================================================


class TestMetricsKPIEngine:
    """Verify exact quantitative calculations of `quadruped_tests.metrics`."""

    def test_attitude_metrics_exact(self) -> None:
        t = np.linspace(0.0, 2.0, 201)
        # Constant roll = 3.0 deg -> RMSE = 3.0, max = 3.0, mean = 3.0
        roll = np.full_like(t, 3.0)
        # Alternating pitch = ±4.0 deg -> RMSE = 4.0, max = 4.0, mean ~ 0.0
        pitch = np.where(np.arange(t.size) % 2 == 0, 4.0, -4.0)

        kpi = compute_attitude_metrics(t, roll, pitch, t_start_s=0.5, t_end_s=1.5)
        assert kpi["roll_rmse_deg"] == pytest.approx(3.0, abs=1e-9)
        assert kpi["pitch_rmse_deg"] == pytest.approx(4.0, abs=1e-9)
        assert kpi["max_abs_roll_deg"] == pytest.approx(3.0, abs=1e-9)
        assert kpi["max_abs_pitch_deg"] == pytest.approx(4.0, abs=1e-9)
        assert kpi["mean_roll_deg"] == pytest.approx(3.0, abs=1e-9)
        assert abs(kpi["mean_pitch_deg"]) < 0.1
        assert kpi["num_samples"] == 101

    def test_settling_time_damped_and_unsettled(self) -> None:
        dt = 0.01
        t = np.arange(0.0, 3.0 + 1e-9, dt)
        t_imp = 0.5

        # Construct a synthetic impulse response:
        #   t < 0.5: 0 deg
        #   0.5 <= t <= 0.7: linear ramp to 8.0 deg peak at t=0.7 (time_to_peak = 0.2 s)
        #   t > 0.7: exponential decay 8.0 * exp(-(t - 0.7) / 0.35)
        sig = np.zeros_like(t)
        ramp_mask = (t >= t_imp) & (t <= 0.7)
        sig[ramp_mask] = 8.0 * (t[ramp_mask] - t_imp) / 0.2
        decay_mask = t > 0.7
        sig[decay_mask] = 8.0 * np.exp(-(t[decay_mask] - 0.7) / 0.35)

        res = compute_settling_time(t, sig, t_impulse_s=t_imp, band_deg=2.0, hold_s=0.4)
        assert res["settled"] is True
        assert res["peak_deflection_deg"] == pytest.approx(8.0, abs=1e-6)
        assert res["time_to_peak_s"] == pytest.approx(0.20, abs=1e-6)
        # Analytical crossing of 2.0 deg: 0.7 + 0.35 * ln(4) = 1.1852 s -> dt = 0.6852 s
        expected_settle = 0.2 + 0.35 * math.log(4.0)
        assert res["settling_time_s"] == pytest.approx(expected_settle, abs=0.015)

        # Unsettled case: persistent 5.0 deg oscillation
        sig_unsettled = np.where(t >= t_imp, 5.0, 0.0)
        res_u = compute_settling_time(
            t, sig_unsettled, t_impulse_s=t_imp, band_deg=2.0, hold_s=0.4
        )
        assert res_u["settled"] is False
        assert res_u["settling_time_s"] is None

    def test_joint_tracking_and_foot_placement_metrics(self) -> None:
        cmd = np.zeros((10, 12), dtype=float)
        meas = np.full((10, 12), 0.05, dtype=float)
        meas[0, 0] = 0.10

        jt = compute_joint_tracking_metrics(cmd, meas)
        assert jt["max_abs_err_rad"] == pytest.approx(0.10, abs=1e-9)
        assert jt["max_abs_err_deg"] == pytest.approx(math.degrees(0.10), abs=1e-6)
        assert jt["rmse_rad"] > 0.05
        assert len(jt["per_joint_rmse_rad"]) == 12

        # Foot placement: 3 mm X error, 4 mm Z error -> exact 5 mm 3D Euclidean error
        tgt = np.zeros((20, 4, 3), dtype=float)
        act = np.zeros((20, 4, 3), dtype=float)
        act[:, :, 0] = 0.003
        act[:, :, 2] = -0.004

        fp = compute_foot_placement_metrics(tgt, act)
        assert fp["rmse_3d_mm"] == pytest.approx(5.0, abs=1e-9)
        assert fp["max_3d_err_mm"] == pytest.approx(5.0, abs=1e-9)
        assert fp["z_rmse_mm"] == pytest.approx(4.0, abs=1e-9)
        assert fp["z_max_abs_err_mm"] == pytest.approx(4.0, abs=1e-9)
        assert fp["per_leg_rmse_3d_mm"] == pytest.approx([5.0, 5.0, 5.0, 5.0], abs=1e-9)

    def test_locomotion_effort_proxy_and_reduction_pct(self) -> None:
        t = np.linspace(0.0, 4.0, 41)
        x = 0.15 * t  # dx = 0.60 m
        y = np.zeros_like(t)
        z = np.full_like(t, 0.215)
        z[10] = 0.195

        loc = compute_locomotion_metrics(t, x, y, z)
        assert loc["dx_m"] == pytest.approx(0.60, abs=1e-9)
        assert loc["dy_m"] == pytest.approx(0.0, abs=1e-9)
        assert loc["mean_speed_mps"] == pytest.approx(0.15, abs=1e-9)
        assert loc["min_z_m"] == pytest.approx(0.195, abs=1e-9)
        assert loc["mean_z_m"] == pytest.approx(float(np.mean(z)), abs=1e-9)

        vel = np.full((10, 12), 2.0, dtype=float)
        err = np.full((10, 12), 0.02, dtype=float)
        eff = compute_effort_proxy(vel, err, kp_eff=100.0)
        assert eff["rms_velocity_rads"] == pytest.approx(2.0, abs=1e-9)
        assert eff["effort_index_nm"] == pytest.approx(2.0, abs=1e-9)
        # 12 joints * |2.0 N*m * 2.0 rad/s| = 48.0 W
        assert eff["mechanical_power_proxy_w"] == pytest.approx(48.0, abs=1e-9)
        assert eff["is_proxy"] is True

        assert compute_reduction_pct(10.0, 1.5) == pytest.approx(85.0, abs=1e-9)
        assert compute_reduction_pct(10.0, 12.0) == pytest.approx(-20.0, abs=1e-9)
        assert compute_reduction_pct(0.0, 0.0) == pytest.approx(0.0, abs=1e-9)
        assert math.isnan(compute_reduction_pct(0.0, 1.0))
