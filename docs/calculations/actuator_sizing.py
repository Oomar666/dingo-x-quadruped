#!/usr/bin/env python3
"""
Phase 2: First-Principles Mechanical & Actuator Sizing for Adapted Dingo-X Quadruped.

Computes and verifies:
  1. Component-level mass budget (nominal 2.93 kg; design gross 3.20 kg w/ 0.25 kg payload),
     modeling the 4 corner HAA actuators + bearings as discrete corner masses via the
     Parallel-Axis Theorem (positive-definite & triangle-inequality verified).
  2. Standing-height posture optimization for ALL-TRAILING-KNEE (<<) Dingo-X geometry
     (q2 > 0, q3 < 0 so x_knee < 0 in REP-103 +X forward, +Y left, +Z up).
  3. Exact 3-DOF leg Jacobian serial joint torques (tau_joint = -J^T * F_grf) AND
     actual hip-mounted parallel 4-bar servo shaft torques via virtual work:
         theta_srv = [q1, q2, q2 + q3]^T  =>  J_act = [[1,0,0],[0,1,0],[0,1,1]]
         tau_srv   = J_act^{-T} * tau_joint = [tau_HAA, tau_HFE - tau_KFE, tau_KFE / eta]^T
     across 8 static & dynamic load cases (including 20 deg uphill climb AND downhill brake).
  4. Swing-phase kinematics (both serial joint rates and parallel hip-servo shaft rates).
  5. Datasheet-verified comparison of 6 actuators across all 4 classes using official
     Feetech ST-3250-C001 ratings (16 kg*cm = 1.57 N*m continuous, 50 kg*cm = 4.90 N*m stall,
     0.133 s/60 deg = 7.87 rad/s, 4.2 A stall @ 12 V).
  6. Generates docs/calculations/actuator_envelope.png.

Author: Omar Mwafy (Mechatronics Engineering Portfolio)
Foundation: Dingo Quadruped (MIT License, Yerbert/DingoCAD & Yerbert/DingoQuadruped)
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# 1. VERIFIED MECHANICAL GEOMETRY (Adapted Dingo-X, REP-103, Trailing Knee <<)
# ---------------------------------------------------------------------------
G = 9.81  # m/s^2

L_BODY_X = 0.2233   # Front-to-rear HAA distance (2 * 0.11165 m, verified Dingo URDF)
W_BODY_Y = 0.1220   # Left-to-right HAA distance (2 * 0.0610 m, verified Dingo URDF)
L1_HIP = 0.0520     # Lateral hip offset (adapted +2.4 mm from 49.6 mm for STS3250 pocket)
L2_THIGH = 0.1300   # Thigh length HFE -> KFE (verified Dingo)
L3_SHIN = 0.1381    # Shin length KFE -> foot sphere center (verified Dingo)
R_FOOT = 0.0140     # Compliant hemispherical TPU/rubber foot radius
H_NOM = 0.2150      # Optimized nominal standing height (~76% of L2+L3+R_FOOT)
H_CROUCH = 0.1450   # Deep crouch recovery height (retains 70 mm downward compliance)

# 4-bar knee pushrod linkage mechanical efficiency (M3 ball-joint rod ends + 684ZZ bearings)
ETA_LINKAGE = 0.90

# Parallel 4-bar actuation Jacobian: theta_srv = J_act @ q_joint (nominal 1:1 parallelogram)
#   theta_srv1 = q1 (HAA direct)
#   theta_srv2 = q2 (HFE direct)
#   theta_srv3 = q2 + q3 (KFE hip-mounted servo driving shin angle relative to hip_link)
J_ACT = np.array([
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 1.0, 1.0],
])
J_ACT_INV_T = np.linalg.inv(J_ACT).T  # [[1, 0, 0], [0, 1, -1], [0, 0, 1]]


# ---------------------------------------------------------------------------
# 2. COMPONENT MASS BUDGET & INERTIA TENSORS (Discrete Corner Masses)
# ---------------------------------------------------------------------------
@dataclass
class CuboidComponent:
    name: str
    mass: float                       # kg
    dims: Tuple[float, float, float]  # (lx, ly, lz) m
    com: Tuple[float, float, float]   # (x, y, z) m relative to base_link origin


def cuboid_inertia(mass: float, dims: Tuple[float, float, float]) -> np.ndarray:
    lx, ly, lz = dims
    return np.diag([
        (1.0 / 12.0) * mass * (ly**2 + lz**2),
        (1.0 / 12.0) * mass * (lx**2 + lz**2),
        (1.0 / 12.0) * mass * (lx**2 + ly**2),
    ])


def composite_inertia(components: List[CuboidComponent]) -> Tuple[float, np.ndarray, np.ndarray]:
    total_mass = sum(c.mass for c in components)
    com = sum(c.mass * np.array(c.com) for c in components) / total_mass
    I_total = np.zeros((3, 3))
    for c in components:
        I_local = cuboid_inertia(c.mass, c.dims)
        r = np.array(c.com) - com
        I_shift = c.mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        I_total += I_local + I_shift
    return total_mass, com, I_total


def verify_inertia_tensor(name: str, I: np.ndarray) -> None:
    assert np.allclose(I, I.T, atol=1e-10), f"{name}: inertia not symmetric"
    eigvals = np.linalg.eigvalsh(I)
    assert np.all(eigvals > 0.0), f"{name}: inertia not positive-definite: {eigvals}"
    e0, e1, e2 = np.sort(eigvals)
    assert e0 + e1 > e2, f"{name}: fails triangle inequality ({e0}+{e1} <= {e2})"


def build_mass_budget(include_payload: bool = True) -> Dict[str, object]:
    """
    Physically grounded mass budget for Dingo-X with discrete 4-corner HAA actuator masses
    so base_link Iyy/Izz accurately reflect true mass distribution for Phase 9 PID tuning.
    """
    hx = L_BODY_X / 2.0  # 0.11165 m
    hy_srv = 0.0450      # HAA servo CoM offset from centerline (inboard of 0.061 m bearing plane)
    base_components = [
        CuboidComponent("ABS/PETG Chassis Shell + Plates + Fasteners", 0.510, (0.280, 0.130, 0.068), (0.000, 0.000, 0.000)),
        # 4 discrete corner HAA STS3250 servos (74.5 g) + 6705-2RS bearing & mount (15.5 g) = 90 g each
        CuboidComponent("FL HAA STS3250 + 6705-2RS Bearing", 0.090, (0.045, 0.025, 0.035), (+hx, +hy_srv, -0.008)),
        CuboidComponent("FR HAA STS3250 + 6705-2RS Bearing", 0.090, (0.045, 0.025, 0.035), (+hx, -hy_srv, -0.008)),
        CuboidComponent("RL HAA STS3250 + 6705-2RS Bearing", 0.090, (0.045, 0.025, 0.035), (-hx, +hy_srv, -0.008)),
        CuboidComponent("RR HAA STS3250 + 6705-2RS Bearing", 0.090, (0.045, 0.025, 0.035), (-hx, -hy_srv, -0.008)),
        CuboidComponent("4S 2200mAh LiPo (Centered Belly Tray)", 0.230, (0.105, 0.035, 0.032), (0.000, 0.000, -0.018)),
        CuboidComponent("SBC (RPi4) + Dual 15A 12V Bucks + Bus Hub", 0.245, (0.120, 0.085, 0.028), (0.002, 0.000, 0.014)),
        CuboidComponent("IMU (BMI088/BNO085) + E-Stop + Harness", 0.045, (0.050, 0.040, 0.015), (0.000, 0.000, 0.024)),
    ]
    if include_payload:
        base_components.append(
            CuboidComponent("Sensor Payload Margin (RGB-D / 2D LiDAR)", 0.250, (0.090, 0.060, 0.040), (0.005, 0.000, 0.052))
        )

    base_mass, base_com, base_I = composite_inertia(base_components)
    verify_inertia_tensor("base_link", base_I)

    # Single leg masses (x4 mirrored legs)
    # Both HFE & KFE servos (2 x 74.5 g = 149 g) sit on hip_link, keeping thigh/shin light
    m_hip_link = 0.220    # 2x STS3250 (0.149 kg) + ABS hub + 684ZZ/F4-10M bearings (0.071 kg)
    m_thigh_link = 0.075  # ABS upper leg + M3 pushrod linkage + bearings
    m_shin_link = 0.065   # ABS/PETG lower leg + contact-sensor cable channel
    m_foot_link = 0.025   # Compliant hemispherical TPU/rubber foot + micro-switch/FSR
    m_leg_total = m_hip_link + m_thigh_link + m_shin_link + m_foot_link
    total_mass = base_mass + 4.0 * m_leg_total

    I_hip = cuboid_inertia(m_hip_link, (0.070, 0.055, 0.050))
    I_thigh = cuboid_inertia(m_thigh_link, (0.028, 0.024, L2_THIGH))
    I_shin = cuboid_inertia(m_shin_link, (0.022, 0.020, L3_SHIN))
    I_foot = (2.0 / 5.0) * m_foot_link * (R_FOOT**2) * np.eye(3)
    for nm, mat in [("hip", I_hip), ("thigh", I_thigh), ("shin", I_shin), ("foot", I_foot)]:
        verify_inertia_tensor(nm, mat)

    return {
        "base_components": base_components,
        "base_mass": base_mass,
        "base_com": base_com,
        "base_I": base_I,
        "m_hip_link": m_hip_link,
        "m_thigh_link": m_thigh_link,
        "m_shin_link": m_shin_link,
        "m_foot_link": m_foot_link,
        "m_leg_total": m_leg_total,
        "total_mass": total_mass,
        "I_hip": I_hip,
        "I_thigh": I_thigh,
        "I_shin": I_shin,
        "I_foot": I_foot,
    }


# ---------------------------------------------------------------------------
# 3. ANALYTICAL 3-DOF LEG FK, IK & JACOBIAN (REP-103, Trailing Knee << Locked)
# ---------------------------------------------------------------------------
# Frame: +X forward, +Y left, +Z up.
# Joint axes: HAA = +X, HFE = +Y, KFE = +Y.
# Zero pose q = [0, 0, 0]: leg hangs straight down (-Z).
# Right-hand rotation about +Y maps [0, 0, -L]^T -> [-L*sin(q), 0, -L*cos(q)]^T.
# Therefore:
#   - Trailing knee (<<, matching stock DingoCAD, x_knee < 0): q2 > 0, q3 < 0.
#   - Leading knee  (>>, x_knee > 0):                          q2 < 0, q3 > 0.


def leg_fk(q: np.ndarray, side: int = 1) -> np.ndarray:
    q1, q2, q3 = q
    l1 = side * L1_HIP
    x_h = -L2_THIGH * math.sin(q2) - L3_SHIN * math.sin(q2 + q3)
    y_h = l1
    z_h = -L2_THIGH * math.cos(q2) - L3_SHIN * math.cos(q2 + q3)
    c1, s1 = math.cos(q1), math.sin(q1)
    return np.array([x_h, c1 * y_h - s1 * z_h, s1 * y_h + c1 * z_h])


def leg_knee_pos(q: np.ndarray, side: int = 1) -> np.ndarray:
    q1, q2, _ = q
    l1 = side * L1_HIP
    x_h = -L2_THIGH * math.sin(q2)
    y_h = l1
    z_h = -L2_THIGH * math.cos(q2)
    c1, s1 = math.cos(q1), math.sin(q1)
    return np.array([x_h, c1 * y_h - s1 * z_h, s1 * y_h + c1 * z_h])


def leg_ik(p: np.ndarray, side: int = 1, trailing_knee: bool = True) -> np.ndarray:
    """
    Closed-form analytical IK in hip frame.
      trailing_knee=True  -> all-back '<<' configuration (x_knee < 0, q2 > 0, q3 < 0) [LOCKED]
      trailing_knee=False -> forward '>>' configuration  (x_knee > 0, q2 < 0, q3 > 0)
    """
    x, y, z = p
    l1 = side * L1_HIP
    d = math.sqrt(max(y**2 + z**2 - l1**2, 1e-9))
    q1 = math.atan2(y, -z) - math.atan2(l1, d)

    r2 = x**2 + d**2
    cos_q3 = max(-1.0, min(1.0, (r2 - L2_THIGH**2 - L3_SHIN**2) / (2.0 * L2_THIGH * L3_SHIN)))
    # Trailing knee (x_knee < 0) requires q3 < 0 so shin bends forward (+X) under hip
    q3 = -math.acos(cos_q3) if trailing_knee else +math.acos(cos_q3)

    phi = math.atan2(-x, d)
    beta = math.atan2(L3_SHIN * math.sin(q3), L2_THIGH + L3_SHIN * math.cos(q3))
    q2 = phi - beta
    return np.array([q1, q2, q3])


def leg_jacobian(q: np.ndarray, side: int = 1) -> np.ndarray:
    q1, q2, q3 = q
    l1 = side * L1_HIP
    c1, s1 = math.cos(q1), math.sin(q1)
    c2, s2 = math.cos(q2), math.sin(q2)
    c23, s23 = math.cos(q2 + q3), math.sin(q2 + q3)

    z_h = -L2_THIGH * c2 - L3_SHIN * c23
    dz_dq2 = L2_THIGH * s2 + L3_SHIN * s23
    dz_dq3 = L3_SHIN * s23
    dx_dq2 = -L2_THIGH * c2 - L3_SHIN * c23
    dx_dq3 = -L3_SHIN * c23

    return np.array([
        [0.0,                   dx_dq2,      dx_dq3],
        [-s1 * l1 - c1 * z_h,  -s1 * dz_dq2, -s1 * dz_dq3],
        [c1 * l1 - s1 * z_h,    c1 * dz_dq2,  c1 * dz_dq3],
    ])


def serial_to_parallel_servo_torque(tau_joint: np.ndarray) -> np.ndarray:
    """
    Map serial joint torques [tau_HAA, tau_HFE, tau_KFE] to actual hip-mounted servo shaft
    torques [tau_srv_HAA, tau_srv_HFE, tau_srv_KFE] via virtual work:
      tau_srv_HAA = tau_HAA
      tau_srv_HFE = tau_HFE - tau_KFE          (HFE reacts KFE pushrod torque!)
      tau_srv_KFE = tau_KFE / ETA_LINKAGE      (includes 4-bar pushrod friction loss)
    """
    tau_srv = J_ACT_INV_T @ tau_joint
    tau_srv[2] /= ETA_LINKAGE
    return tau_srv


# ---------------------------------------------------------------------------
# 4. STATIC, THERMAL RMS & DYNAMIC PEAK TORQUE ANALYSIS (Serial + Parallel)
# ---------------------------------------------------------------------------
@dataclass
class LoadCase:
    name: str
    foot_pos: np.ndarray
    f_grf: np.ndarray
    duty_cycle: float  # 1.0=steady, 0.5=trot, 0.75=crawl (4-phase), 0.0=transient peak


def compute_load_cases(m_design: float) -> List[LoadCase]:
    W = m_design * G
    z_nom = -(H_NOM - R_FOOT)        # -0.201 m
    z_crouch = -(H_CROUCH - R_FOOT)  # -0.131 m
    y_nom = L1_HIP

    th_ramp = math.radians(20.0)
    fz_ramp = 0.60 * W * math.cos(th_ramp)
    fx_ramp = 0.60 * W * math.sin(th_ramp)

    ph_roll = math.radians(15.0)
    fz_roll = 0.55 * W * math.cos(ph_roll)
    fy_roll = 0.55 * W * math.sin(ph_roll)

    return [
        LoadCase("1. Static Stand (4-leg flat, 100% duty)",
                 np.array([0.00, y_nom, z_nom]), np.array([0.0, 0.0, 0.25 * W]), duty_cycle=1.00),
        LoadCase("2. Crawl Tripod Stance (3-leg, 4-phase)",
                 np.array([-0.025, y_nom, z_nom]), np.array([0.0, 0.0, 0.42 * W]), duty_cycle=0.75),
        LoadCase("3. Trot Nominal Stance (2-leg flat, 50%)",
                 np.array([-0.030, y_nom, z_nom]), np.array([0.06 * W, 0.0, 0.50 * W]), duty_cycle=0.50),
        LoadCase("4. Trot Touchdown Impact (k_dyn=1.6 peak)",
                 np.array([0.045, y_nom, z_nom]), np.array([-0.12 * W, 0.0, 0.80 * W]), duty_cycle=0.00),
        LoadCase("5. Ramp 20 deg Uphill Climb (rear, peak)",
                 np.array([-0.030, y_nom, z_nom]), np.array([+fx_ramp, 0.0, fz_ramp]), duty_cycle=0.00),
        LoadCase("6. Ramp 20 deg Downhill Brake (front, peak)",
                 np.array([+0.030, y_nom, z_nom]), np.array([-fx_ramp, 0.0, fz_ramp]), duty_cycle=0.00),
        LoadCase("7. Cross-Slope 15 deg Roll (2-leg, peak)",
                 np.array([0.00, y_nom + 0.015, z_nom]), np.array([0.0, fy_roll, fz_roll]), duty_cycle=0.00),
        LoadCase("8. Deep Crouch Push-Up (h=0.145 m, 4-leg)",
                 np.array([0.00, y_nom, z_crouch]), np.array([0.0, 0.0, 0.35 * W]), duty_cycle=0.00),
    ]


def compute_swing_kinematics(budget: Dict[str, object]) -> Dict[str, float]:
    """
    Brisk trot swing envelope (trailing-knee <<):
      f_gait = 1.6 Hz, duty = 0.50 -> T_swing = 0.3125 s
      stride = 0.11 m, clearance = 0.038 m -> v_body = 0.176 m/s
    Computes both serial joint speeds and parallel hip-servo shaft speeds (d(q2+q3)/dt).
    """
    T_swing = 0.3125
    stride = 0.110
    clearance = 0.038
    z_nom = -(H_NOM - R_FOOT)

    N = 200
    ts = np.linspace(0.0, T_swing, N)
    dt = ts[1] - ts[0]
    qs = np.zeros((N, 3))
    for i, t in enumerate(ts):
        s = t / T_swing
        x = -0.5 * stride + stride * (s - math.sin(2.0 * math.pi * s) / (2.0 * math.pi))
        z = z_nom + clearance * 0.5 * (1.0 - math.cos(2.0 * math.pi * s))
        qs[i] = leg_ik(np.array([x, L1_HIP, z]), side=1, trailing_knee=True)

    qd = np.gradient(qs, dt, axis=0)
    qdd = np.gradient(qd, dt, axis=0)

    # Parallel hip-mounted servo shaft velocities & accelerations: theta_srv = J_ACT @ q
    theta_srv_d = (J_ACT @ qd.T).T
    theta_srv_dd = (J_ACT @ qdd.T).T

    m_th = budget["m_thigh_link"]
    m_sh = budget["m_shin_link"]
    m_ft = budget["m_foot_link"]
    I_kfe = (1.0 / 3.0) * m_sh * (L3_SHIN**2) + m_ft * (L3_SHIN**2)
    I_hfe = (1.0 / 3.0) * m_th * (L2_THIGH**2) + (m_sh + m_ft) * (L2_THIGH**2 + 0.5 * L3_SHIN**2)

    tau_sw_hfe = I_hfe * np.max(np.abs(qdd[:, 1])) + (m_th * 0.5 * L2_THIGH + (m_sh + m_ft) * L2_THIGH) * G
    tau_sw_kfe = I_kfe * np.max(np.abs(qdd[:, 2])) + (m_sh * 0.5 * L3_SHIN + m_ft * L3_SHIN) * G

    return {
        "T_swing_s": T_swing,
        "stride_m": stride,
        "clearance_m": clearance,
        "w_max_haa": float(np.max(np.abs(qd[:, 0]))),
        "w_max_hfe": float(np.max(np.abs(qd[:, 1]))),
        "w_max_kfe_joint": float(np.max(np.abs(qd[:, 2]))),
        "w_max_kfe_srv": float(np.max(np.abs(theta_srv_d[:, 2]))),
        "a_max_hfe": float(np.max(np.abs(qdd[:, 1]))),
        "a_max_kfe_srv": float(np.max(np.abs(theta_srv_dd[:, 2]))),
        "tau_swing_hfe": float(tau_sw_hfe),
        "tau_swing_kfe": float(tau_sw_kfe),
    }


# ---------------------------------------------------------------------------
# 5. DATASHEET-VERIFIED CANDIDATE ACTUATORS (ALL 4 CLASSES)
# ---------------------------------------------------------------------------
@dataclass
class ActuatorSpec:
    name: str
    category: str
    voltage_v: float
    stall_torque_nm: float
    continuous_torque_nm: float
    peak_usable_nm: float
    no_load_speed_rads: float
    stall_current_a: float
    mass_g: float
    dims_mm: str
    feedback: str
    unit_price_usd: float


ACTUATORS = [
    ActuatorSpec(
        "DS3235SG (Stock Dingo)",
        "Digital Hobby PWM Servo",
        7.4, 3.43, 0.75, 2.25, 9.52, 2.3, 60.0,
        "40.0 x 20.0 x 38.5", "None (Open-loop PWM)", 22.0,
    ),
    ActuatorSpec(
        "Feetech STS3215 (12V)",
        "Smart Serial-Bus Servo",
        12.0, 2.94, 0.98, 2.20, 4.71, 2.7, 55.0,
        "45.2 x 24.7 x 35.0", "12-bit Pos/Vel/Load/V/I/Temp", 23.0,
    ),
    ActuatorSpec(
        "Feetech STS3250 (12V)",
        "Smart Coreless Bus Servo",
        12.0, 4.90, 1.57, 3.68, 7.87, 4.2, 74.5,
        "45.22 x 24.72 x 35.0", "12-bit Pos/Vel/Load/V/I/Temp", 45.0,
    ),
    ActuatorSpec(
        "Dynamixel XM430-W350-T",
        "Industrial Smart Servo",
        12.0, 4.10, 0.82, 3.08, 4.82, 2.3, 82.0,
        "46.5 x 28.5 x 34.0", "12-bit Pos/Vel/Current/Temp", 310.0,
    ),
    ActuatorSpec(
        "SteadyWin GIM4305-10",
        "Integrated BLDC QDD (CAN)",
        24.0, 3.82, 1.05, 3.47, 32.7, 15.0, 150.0,
        "Dia 53.0 x 26.0 (Redesign)", "14-bit Enc + FOC Current", 110.0,
    ),
    ActuatorSpec(
        "Pololu 25D 12V HP 99:1",
        "Geared DC + 48CPR Enc",
        12.0, 2.84, 0.39, 1.18, 10.5, 5.0, 105.0,
        "Dia 25.0 x 69.0 (No Fit)", "Quadrature (Ext. Driver)", 48.0,
    ),
]


def generate_plot(
    m_design: float,
    req_rms_nm: float,
    req_peak_nm: float,
    req_speed_rads: float,
    out_path: str,
) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(16.8, 5.3), dpi=160)
    fig.patch.set_facecolor("#FFFFFF")
    ax1, ax2, ax3 = axes

    # Panel 1: Standing Height Optimization (Trailing Knee <<)
    hs = np.linspace(0.145, 0.255, 80)
    kfe_rms, hfe_rms = [], []
    W = m_design * G
    for h in hs:
        z = -(h - R_FOOT)
        q = leg_ik(np.array([0.0, L1_HIP, z]), side=1, trailing_knee=True)
        J = leg_jacobian(q, side=1)
        tau_j = -J.T @ np.array([0.0, 0.0, 0.50 * W])
        tau_s = np.abs(serial_to_parallel_servo_torque(tau_j))
        kfe_rms.append(math.sqrt(0.50) * tau_s[2])
        hfe_rms.append(math.sqrt(0.50) * tau_s[1])

    ax1.plot(hs * 1000, kfe_rms, color="#1F77B4", linewidth=2.4, label="KFE Servo Trot RMS (incl. η=0.90)")
    ax1.plot(hs * 1000, hfe_rms, color="#9467BD", linewidth=2.0, linestyle="--", label="HFE Servo Trot RMS (4-Bar Reaction)")
    ax1.axvline(H_NOM * 1000, color="#2CA02C", linestyle="--", linewidth=1.8, label=f"Selected H_nom = {H_NOM*1000:.0f} mm")
    ax1.axvline(190.0, color="#FF7F0E", linestyle=":", linewidth=1.6, label="Naive Crouched (190 mm)")
    ax1.axhline(1.57, color="#D62728", linestyle="-.", linewidth=1.4, label="STS3250 Rated Cont. (1.57 N·m)")
    ax1.set_xlabel("Standing Hip Height (mm)", fontsize=9.5, fontweight="bold")
    ax1.set_ylabel("Hip-Servo Thermal RMS Torque (N·m)", fontsize=9.5, fontweight="bold")
    ax1.set_title("1. Posture Optimization (Trailing Knee <<)", fontsize=10.5, fontweight="bold")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(fontsize=7.3, loc="upper right")

    # Panel 2: Torque Margin Comparison (Continuous vs Peak vs Stall)
    short_names = ["DS3235SG\n(Stock)", "STS3215\n(12V)", "STS3250\n(Selected)", "XM430\nW350-T", "GIM4305\n(BLDC)", "Pololu 25D\n(DC Gear)"]
    x = np.arange(len(ACTUATORS))
    w = 0.26
    ax2.bar(x - w, [a.continuous_torque_nm for a in ACTUATORS], w, label="Continuous (Rated Thermal)", color="#1F77B4")
    ax2.bar(x, [a.peak_usable_nm for a in ACTUATORS], w, label="Usable Peak (<2 s)", color="#FF7F0E")
    ax2.bar(x + w, [a.stall_torque_nm for a in ACTUATORS], w, label="Advertised Stall", color="#D0D0D0", edgecolor="#666")
    ax2.axhline(req_rms_nm, color="#1F77B4", linestyle="--", linewidth=1.6, label=f"Req. RMS ({req_rms_nm:.2f} N·m)")
    ax2.axhline(req_peak_nm, color="#D62728", linestyle="-.", linewidth=1.6, label=f"Req. Peak ({req_peak_nm:.2f} N·m)")
    ax2.set_xticks(x)
    ax2.set_xticklabels(short_names, fontsize=8.0)
    ax2.set_ylabel("Servo Shaft Torque (N·m)", fontsize=9.5, fontweight="bold")
    ax2.set_title("2. Torque Comparison: Thermal vs. Peak vs. Stall", fontsize=10.5, fontweight="bold")
    ax2.grid(axis="y", linestyle=":", alpha=0.6)
    ax2.set_ylim(0, 5.6)
    ax2.legend(fontsize=7.3, loc="upper right")

    # Panel 3: Closed Torque-Speed Operating Envelopes (with vertical peak cutoff lines)
    colors = ["#7F7F7F", "#2CA02C", "#D62728", "#9467BD", "#17BECF", "#8C564B"]
    for a, col in zip(ACTUATORS, colors):
        lw = 2.8 if "STS3250" in a.name else 1.4
        ls = "-" if "STS3250" in a.name else "--"
        tau_line = np.linspace(0, a.peak_usable_nm, 50)
        omega_line = np.minimum(12.0, a.no_load_speed_rads * (1.0 - tau_line / a.stall_torque_nm))
        # Close envelope down to 0 rad/s at peak_usable_nm for clear boundary visibility
        tau_closed = np.append(tau_line, a.peak_usable_nm)
        omega_closed = np.append(omega_line, 0.0)
        ax3.plot(tau_closed, omega_closed, label=a.name.split(" (")[0], color=col, linewidth=lw, linestyle=ls)

    ax3.scatter([req_rms_nm], [req_speed_rads * 0.40], color="#1F77B4", s=80, zorder=6, marker="o", label="Trot RMS Op. Point")
    ax3.scatter([req_peak_nm], [req_speed_rads * 0.20], color="#D62728", s=95, zorder=6, marker="^", label="4-Bar Impact / 20° Ramp Peak")
    ax3.scatter([0.40], [req_speed_rads], color="#2CA02C", s=80, zorder=6, marker="s", label=f"Swing Peak ({req_speed_rads:.2f} rad/s)")
    ax3.set_xlabel("Usable Servo Shaft Torque (N·m)", fontsize=9.5, fontweight="bold")
    ax3.set_ylabel("Shaft Speed (rad/s) [capped @ 12]", fontsize=9.5, fontweight="bold")
    ax3.set_title("3. Closed Torque–Speed Envelopes vs. Duty Points", fontsize=10.5, fontweight="bold")
    ax3.grid(True, linestyle=":", alpha=0.6)
    ax3.set_xlim(0, 4.1)
    ax3.set_ylim(0, 12.2)
    ax3.legend(fontsize=7.1, loc="upper right")

    fig.suptitle("Adapted Dingo-X (3.20 kg Gross, Trailing Knee <<, Parallel 4-Bar) — Actuator Sizing",
                 fontsize=13, fontweight="bold", y=0.99)
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path)
    plt.close(fig)


def main() -> None:
    budget_nom = build_mass_budget(include_payload=False)
    budget_gross = build_mass_budget(include_payload=True)

    print("=" * 98)
    print("PHASE 2 (AUDITED): MECHANICAL & ACTUATOR SIZING — ADAPTED DINGO-X (TRAILING KNEE <<)")
    print("=" * 98)
    print(f"Nominal Robot Mass (no payload)   : {budget_nom['total_mass']:.3f} kg")
    print(f"Design Gross Mass (+0.25 kg load) : {budget_gross['total_mass']:.3f} kg (sized at 3.20 kg)")
    print(f"Base Link Mass (nominal / gross)  : {budget_nom['base_mass']:.3f} / {budget_gross['base_mass']:.3f} kg")
    print(f"Base Link CoM (nominal, m)        : {np.round(budget_nom['base_com'], 4)}")
    print(f"Base Link CoM (gross, m)          : {np.round(budget_gross['base_com'], 4)}")
    print("Base Link Inertia Tensor (nominal, 4 discrete corner HAA masses, kg*m^2):")
    for row in budget_nom["base_I"]:
        print("  ", np.round(row, 6))
    print("Base Link Inertia Tensor (gross, kg*m^2):")
    for row in budget_gross["base_I"]:
        print("  ", np.round(row, 6))

    # Verify IK/FK & Trailing-Knee geometry (x_knee < 0!) for both left and right legs
    for side_lbl, side in [("LEFT (+1)", +1), ("RIGHT (-1)", -1)]:
        p_nom = np.array([0.0, side * L1_HIP, -(H_NOM - R_FOOT)])
        q_nom = leg_ik(p_nom, side=side, trailing_knee=True)
        p_rec = leg_fk(q_nom, side=side)
        p_knee = leg_knee_pos(q_nom, side=side)
        assert np.linalg.norm(p_rec - p_nom) < 1e-12
        assert p_knee[0] < -0.05, f"Trailing knee must have x_knee < 0, got {p_knee[0]}"
        if side == 1:
            print(f"\nLocked Trailing-Knee (<<) Standing Posture (H_nom = {H_NOM*1000:.0f} mm, {side_lbl}):")
            print(f"  Joint Angles (deg): HAA={math.degrees(q_nom[0]):.2f}, HFE={math.degrees(q_nom[1]):+.2f}, KFE={math.degrees(q_nom[2]):+.2f}")
            print(f"  Knee Position (mm): x={p_knee[0]*1000:+.1f} (TRAILING -X), y={p_knee[1]*1000:+.1f}, z={p_knee[2]*1000:+.1f}")
            print(f"  IK/FK Round-Trip Error: {np.linalg.norm(p_rec - p_nom):.2e} m")

    # Verify analytical Jacobian against central finite differences
    q_fd = leg_ik(np.array([0.02, L1_HIP + 0.01, -(H_NOM - R_FOOT)]), side=1, trailing_knee=True)
    J_ana = leg_jacobian(q_fd, side=1)
    eps = 1e-7
    J_num = np.zeros((3, 3))
    for k in range(3):
        dq = np.zeros(3); dq[k] = eps
        J_num[:, k] = (leg_fk(q_fd + dq, side=1) - leg_fk(q_fd - dq, side=1)) / (2 * eps)
    jac_err = float(np.max(np.abs(J_ana - J_num)))
    assert jac_err < 1e-8, f"Jacobian mismatch: {jac_err}"
    print(f"  Analytical vs. Numerical Jacobian Max Error: {jac_err:.2e}")

    # Compute Swing Kinematics
    swing = compute_swing_kinematics(budget_gross)
    tau_sw_srv = np.array([0.05, swing["tau_swing_hfe"], swing["tau_swing_kfe"] / ETA_LINKAGE])

    m_design = 3.20
    cases = compute_load_cases(m_design)

    # Exact 4-phase Crawl RMS for actual hip-mounted parallel servos
    W = m_design * G
    z_nom = -(H_NOM - R_FOOT)
    def srv_abs(foot_p, grf):
        q = leg_ik(foot_p, side=1, trailing_knee=True)
        return np.abs(serial_to_parallel_servo_torque(-leg_jacobian(q, side=1).T @ grf))

    s_heavy = srv_abs(np.array([-0.025, L1_HIP, z_nom]), np.array([0.0, 0.0, 0.42 * W]))
    s_mid = srv_abs(np.array([0.000, L1_HIP, z_nom]), np.array([0.0, 0.0, 0.33 * W]))
    s_light = srv_abs(np.array([0.000, L1_HIP, z_nom]), np.array([0.0, 0.0, 0.25 * W]))
    crawl_4phase_rms = np.sqrt(0.25 * (tau_sw_srv**2 + s_mid**2 + s_heavy**2 + s_light**2))

    print("\n--- SERIAL JOINT vs. PARALLEL 4-BAR SERVO SHAFT TORQUES (m = 3.20 kg, Trailing <<) ---")
    print(f"{'Load Case':44s} | {'J_HFE':>6s} {'J_KFE':>6s} || {'S_HAA':>6s} {'S_HFE':>6s} {'S_KFE':>6s} | {'MaxRMS':>7s}")
    print("-" * 102)

    max_rms = crawl_4phase_rms.copy()
    max_peak = np.zeros(3)
    for c in cases:
        q = leg_ik(c.foot_pos, side=1, trailing_knee=True)
        tau_j = -leg_jacobian(q, side=1).T @ c.f_grf
        tau_s = np.abs(serial_to_parallel_servo_torque(tau_j))
        if "Crawl Tripod" in c.name:
            rms_str = f"{np.max(crawl_4phase_rms):5.3f}*"
        elif c.duty_cycle > 0.0:
            rms = np.sqrt(c.duty_cycle * tau_s**2 + (1.0 - c.duty_cycle) * tau_sw_srv**2)
            max_rms = np.maximum(max_rms, rms)
            rms_str = f"{np.max(rms):6.3f}"
        else:
            rms_str = " (peak)"
        max_peak = np.maximum(max_peak, tau_s)
        print(f"{c.name:44s} | {abs(tau_j[1]):6.3f} {abs(tau_j[2]):6.3f} || "
              f"{tau_s[0]:6.3f} {tau_s[1]:6.3f} {tau_s[2]:6.3f} | {rms_str}")
    print("  (J_* = serial joint torque N*m; S_* = actual hip-mounted parallel servo shaft torque N*m incl. HFE reaction & eta=0.90)")

    req_rms_nm = float(np.max(max_rms))
    req_peak_nm = float(np.max(max_peak))
    req_speed_rads = max(swing["w_max_hfe"], swing["w_max_kfe_srv"])

    # Also compute nominal (2.93 kg, no payload) thermal RMS for full reporting
    scale_nom = budget_nom["total_mass"] / m_design
    req_rms_nom = req_rms_nm * scale_nom

    print("\n--- SWING-PHASE KINEMATICS (f=1.6 Hz, T_sw=0.3125 s, stride=0.11 m, clr=0.038 m) ---")
    print(f"Serial Joint Speed   : HAA={swing['w_max_haa']:.2f}, HFE={swing['w_max_hfe']:.2f}, KFE={swing['w_max_kfe_joint']:.2f} rad/s")
    print(f"Parallel Servo Speed : HFE_srv={swing['w_max_hfe']:.2f}, KFE_srv(q2+q3)={swing['w_max_kfe_srv']:.2f} rad/s")
    print(f"Swing Inertial Torque: HFE={swing['tau_swing_hfe']:.3f} N*m, KFE_srv={swing['tau_swing_kfe']/ETA_LINKAGE:.3f} N*m")

    print("\n--- DESIGN ENVELOPE SUMMARY (ACTUAL HIP-MOUNTED PARALLEL SERVO SHAFTS) ---")
    print(f"Worst Continuous RMS (3.20 kg gross)  : {req_rms_nm:.3f} N*m (HAA={max_rms[0]:.3f}, HFE={max_rms[1]:.3f}, KFE={max_rms[2]:.3f})")
    print(f"Worst Continuous RMS (2.93 kg nominal): {req_rms_nom:.3f} N*m")
    print(f"Worst Short-Duration Peak (3.20 kg)   : {req_peak_nm:.3f} N*m (HAA={max_peak[0]:.3f}, HFE={max_peak[1]:.3f}, KFE={max_peak[2]:.3f})")
    print(f"Worst Parallel Servo Swing Speed      : {req_speed_rads:.2f} rad/s")

    print("\n--- CANDIDATE ACTUATOR SAFETY FACTOR EVALUATION (ALL 4 CLASSES) ---")
    print(f"{'Actuator':25s} | {'SF_cont':>7s} | {'SF_peak':>7s} | {'SF_spd':>6s} | {'12x Cost':>9s} | {'Verdict'}")
    print("-" * 92)
    for a in ACTUATORS:
        sf_c = a.continuous_torque_nm / req_rms_nm
        sf_p = a.peak_usable_nm / req_peak_nm
        sf_s = a.no_load_speed_rads / req_speed_rads
        cost12 = 12.0 * a.unit_price_usd
        passes_mech = (sf_c >= 1.40) and (sf_p >= 1.35) and (sf_s >= 1.45)
        has_fb = "None" not in a.feedback
        fits_dingo = ("Redesign" not in a.dims_mm) and ("No Fit" not in a.dims_mm)
        if passes_mech and has_fb and fits_dingo:
            verdict = "PASS -> SELECTED"
        elif not fits_dingo:
            verdict = "FAIL (Envelope/Redesign)"
        elif not has_fb:
            verdict = "FAIL (Thermal + Open-Loop)"
        else:
            verdict = "FAIL (Torque/Speed Margin)"
        print(f"{a.name:25s} | {sf_c:7.2f} | {sf_p:7.2f} | {sf_s:6.2f} | ${cost12:8.0f} | {verdict}")

    selected = [a for a in ACTUATORS if "STS3250" in a.name][0]
    req_peak_nom = req_peak_nm * scale_nom
    assert selected.continuous_torque_nm / req_rms_nm >= 1.40, "SF_cont gross < 1.40"
    assert selected.continuous_torque_nm / req_rms_nom >= 1.55, "SF_cont nominal < 1.55"
    assert selected.peak_usable_nm / req_peak_nm >= 1.35, "SF_peak gross (w/ k_dyn=1.6) < 1.35"
    assert selected.peak_usable_nm / req_peak_nom >= 1.50, "SF_peak nominal < 1.50"
    assert selected.no_load_speed_rads / req_speed_rads >= 1.45, "SF_spd < 1.45"

    out_png = os.path.join(os.path.dirname(os.path.abspath(__file__)), "actuator_envelope.png")
    generate_plot(m_design, req_rms_nm, req_peak_nm, req_speed_rads, out_png)
    print(f"\n[PASS] All audited Phase 2 assertions PASSED. Plot saved to: {out_png}")


if __name__ == "__main__":
    main()
