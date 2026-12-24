"""Exact coaxial 28T:32T spur gear + planar 4-bar KFE pushrod linkage kinematics.

Strictly matches `cad/specs/dingo_x_cad_params.yaml` (Section 5) and
`docs/calculations/four_bar_linkage_analysis.py`:
  - Coaxial 4-bar loop O-K-B-A solved in the `thigh_link` frame where O=(0, 0)
    (HFE axis / coaxial crank pivot) and K=(0, -L2) (KFE axis) are fixed.
  - External 28T:32T spur gear transfer reverses KFE servo rotation (`rotation_sign = -1.0`):
        theta_srv1 = q1
        theta_srv2 = q2
        theta_srv3 = rotation_sign * gear_ratio * (q2 + theta_rel(q3))
  - Actuation Jacobian `J_act = d(theta_srv) / dq` maps serial joint torques to
    physical servo shaft torques via `tau_srv = J_act^{-T} @ tau_joint`, scaled by
    `1 / eta_linkage` on the KFE servo channel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence, Tuple, Union

import numpy as np
import yaml


@dataclass(frozen=True)
class FourBarParams:
    """Locked Dingo-X coaxial 28T:32T + planar 4-bar pushrod parameters."""

    l2: float = 0.130
    r_crank: float = 0.044
    r_bellcrank: float = 0.038
    l_rod: float = 0.138
    phi_bell_rad: float = math.radians(174.0)
    branch: int = +1
    gear_ratio: float = 32.0 / 28.0
    rotation_sign: float = -1.0
    eta_linkage: float = 0.90

    @classmethod
    def from_yaml(cls, path: Union[str, Path]) -> "FourBarParams":
        """Load 4-bar and coaxial gear parameters from `cad/specs/dingo_x_cad_params.yaml`."""
        with open(Path(path), "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)

        geom = data["geometry"]
        fb = data["four_bar_linkage"]
        gear = fb["coaxial_gear_transfer"]
        dims = fb["linkage_dims"]

        z_pinion = float(gear["z_pinion_kfe_servo"])
        z_crank = float(gear["z_gear_coaxial_crank"])
        phi_deg = dims.get("phi_bell_deg")
        phi_rad = math.radians(float(phi_deg)) if phi_deg is not None else float(dims["phi_bell_rad"])

        return cls(
            l2=float(geom["L2_thigh"]),
            r_crank=float(dims["r_crank_m"]),
            r_bellcrank=float(dims["r_bellcrank_m"]),
            l_rod=float(dims["L_rod_m"]),
            phi_bell_rad=phi_rad,
            branch=int(dims["assembly_branch"]),
            gear_ratio=z_crank / z_pinion,
            rotation_sign=float(gear["rotation_sign"]),
            eta_linkage=float(fb["mechanical_efficiency"]),
        )


class FourBarLinkage:
    """Exact closed-form coaxial 4-bar pushrod kinematics, Jacobian, and torque map."""

    def __init__(self, params: Optional[FourBarParams] = None) -> None:
        self.params: FourBarParams = params if params is not None else FourBarParams()

    @staticmethod
    def _validate_vec3(vec: Sequence[float] | np.ndarray, name: str) -> np.ndarray:
        arr = np.asarray(vec, dtype=float)
        if arr.shape != (3,):
            raise ValueError(f"{name} must have shape (3,), got {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ValueError(f"{name} contains non-finite values (NaN/Inf): {arr}")
        return arr

    def _loop_geometry(self, q3: float) -> Tuple[float, float, float, float, float, float]:
        """Compute `(theta_rel, ang_b, ax, az, bx, bz)` in thigh frame."""
        if not math.isfinite(q3):
            raise ValueError(f"q3 must be finite, got {q3!r}")

        p = self.params
        ang_b = q3 + p.phi_bell_rad
        bx = -p.r_bellcrank * math.sin(ang_b)
        bz = -p.l2 - p.r_bellcrank * math.cos(ang_b)

        dist = math.hypot(bx, bz)
        if dist <= 1e-12:
            raise ValueError("Degenerate 4-bar loop: bellcrank pin coincides with HFE pivot.")

        cos_psi = (p.r_crank * p.r_crank + dist * dist - p.l_rod * p.l_rod) / (
            2.0 * p.r_crank * dist
        )
        if abs(cos_psi) >= 1.0:
            raise ValueError(
                f"4-bar forward loop closure infeasible at q3={q3:.6f} rad "
                f"(|cos_psi|={abs(cos_psi):.6f} >= 1.0)."
            )

        psi = math.acos(cos_psi)
        a_v = math.atan2(-bx, -bz)
        theta_rel = a_v + p.branch * psi

        ax = -p.r_crank * math.sin(theta_rel)
        az = -p.r_crank * math.cos(theta_rel)
        return theta_rel, ang_b, ax, az, bx, bz

    def theta_rel_from_q3(self, q3: float) -> float:
        """Exact closed-form 4-bar loop closure: knee angle `q3` -> crank angle `theta_rel`."""
        theta_rel, _, _, _, _, _ = self._loop_geometry(float(q3))
        return float(theta_rel)

    def q3_from_theta_rel(self, theta_rel: float) -> float:
        """Exact closed-form inverse 4-bar loop closure: `theta_rel` -> knee angle `q3`."""
        if not math.isfinite(theta_rel):
            raise ValueError(f"theta_rel must be finite, got {theta_rel!r}")

        p = self.params
        ax = -p.r_crank * math.sin(theta_rel)
        az = -p.r_crank * math.cos(theta_rel)

        # Vector W = A - K in thigh frame (K = (0, -l2))
        wx = ax
        wz = az + p.l2
        d_ka = math.hypot(wx, wz)
        if d_ka <= 1e-12:
            raise ValueError("Degenerate inverse 4-bar loop: crank pin coincides with KFE pivot.")

        cos_alp = (p.r_bellcrank * p.r_bellcrank + d_ka * d_ka - p.l_rod * p.l_rod) / (
            2.0 * p.r_bellcrank * d_ka
        )
        if abs(cos_alp) >= 1.0:
            raise ValueError(
                f"4-bar inverse loop closure infeasible at theta_rel={theta_rel:.6f} rad "
                f"(|cos_alp|={abs(cos_alp):.6f} >= 1.0)."
            )

        alp = math.acos(cos_alp)
        a_w = math.atan2(-wx, -wz)
        ang_b = a_w - p.branch * alp

        q3 = ang_b - p.phi_bell_rad
        # Wrap cleanly into (-pi, +pi]
        q3 = (q3 + math.pi) % (2.0 * math.pi) - math.pi
        return float(q3)

    def joint_to_servo(self, q: Sequence[float] | np.ndarray) -> np.ndarray:
        """Map serial joint angles `[q1, q2, q3]` to servo shaft angles `[th1, th2, th3]`."""
        q_arr = self._validate_vec3(q, "q")
        q1, q2, q3 = float(q_arr[0]), float(q_arr[1]), float(q_arr[2])

        theta_rel = self.theta_rel_from_q3(q3)
        theta_srv3 = self.params.rotation_sign * self.params.gear_ratio * (q2 + theta_rel)
        return np.array([q1, q2, theta_srv3], dtype=float)

    def servo_to_joint(self, theta_srv: Sequence[float] | np.ndarray) -> np.ndarray:
        """Exact inverse mapping from servo shaft angles `[th1, th2, th3]` to `[q1, q2, q3]`."""
        th_arr = self._validate_vec3(theta_srv, "theta_srv")
        th1, th2, th3 = float(th_arr[0]), float(th_arr[1]), float(th_arr[2])

        q1 = th1
        q2 = th2
        theta_crank = th3 / (self.params.rotation_sign * self.params.gear_ratio)
        theta_rel = theta_crank - q2
        q3 = self.q3_from_theta_rel(theta_rel)
        return np.array([q1, q2, q3], dtype=float)

    def transmission_angle(self, q3: float) -> float:
        """Return pushrod-to-bellcrank transmission angle `gamma_B` in radians."""
        _, ang_b, ax, az, bx, bz = self._loop_geometry(float(q3))
        p = self.params

        rx = (ax - bx) / p.l_rod
        rz = (az - bz) / p.l_rod
        ux = -math.sin(ang_b)
        uz = -math.cos(ang_b)

        dot_b = max(-1.0, min(1.0, rx * (-ux) + rz * (-uz)))
        return float(math.acos(dot_b))

    def dtheta_rel_dq3(self, q3: float) -> float:
        """Compute exact analytical derivative `d(theta_rel) / d(q3)` via implicit differentiation."""
        theta_rel, ang_b, ax, az, bx, bz = self._loop_geometry(float(q3))
        p = self.params

        # Pushrod vector R = A - B
        rx = ax - bx
        rz = az - bz

        # dA / d(theta_rel) and dB / d(q3)
        dax = -p.r_crank * math.cos(theta_rel)
        daz = p.r_crank * math.sin(theta_rel)
        dbx = -p.r_bellcrank * math.cos(ang_b)
        dbz = p.r_bellcrank * math.sin(ang_b)

        denom = rx * dax + rz * daz
        if abs(denom) <= 1e-12:
            raise ValueError(f"4-bar kinematic toggle singularity at q3={q3:.6f} rad.")

        return float((rx * dbx + rz * dbz) / denom)

    def actuation_jacobian(self, q: Sequence[float] | np.ndarray) -> np.ndarray:
        """Return exact 3x3 actuation Jacobian `J_act = d(theta_srv) / dq`."""
        q_arr = self._validate_vec3(q, "q")
        q3 = float(q_arr[2])

        sg = self.params.rotation_sign * self.params.gear_ratio
        dth_dq3 = self.dtheta_rel_dq3(q3)

        return np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, sg, sg * dth_dq3],
            ],
            dtype=float,
        )

    def joint_torque_to_servo_torque(
        self,
        q: Sequence[float] | np.ndarray,
        tau_joint: Sequence[float] | np.ndarray,
    ) -> np.ndarray:
        """Map serial joint torques to servo shaft torques (`J_act^{-T} @ tau_joint`, 1/eta on KFE)."""
        q_arr = self._validate_vec3(q, "q")
        tau_arr = self._validate_vec3(tau_joint, "tau_joint")

        j_act = self.actuation_jacobian(q_arr)
        tau_srv = np.linalg.solve(j_act.T, tau_arr)
        tau_srv[2] /= self.params.eta_linkage
        return tau_srv
