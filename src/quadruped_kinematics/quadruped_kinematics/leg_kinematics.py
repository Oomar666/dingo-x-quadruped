"""Pure NumPy/math analytical 3-DOF leg FK/IK, Jacobian, and SE(3) body kinematics.

Strictly implements the Dingo-X Master Architecture Contract
(`docs/ARCHITECTURE_CONTRACT.md`, Sections 1, 2, 3, and 5.5) and
`cad/specs/dingo_x_cad_params.yaml`:
  - Coordinate convention: ROS REP-103 (+X forward, +Y left, +Z up).
  - Joint axes (zero pose along -Z): HAA = +X, HFE = +Y, KFE = +Y.
  - All-trailing-knee ('<<') configuration: q2 > 0 (x_knee < 0), q3 < 0.
  - Canonical leg order: [0: fl, 1: fr, 2: rl, 3: rr].
  - Canonical 12-joint order: [fl_haa..fl_kfe, fr_haa..fr_kfe, rl_haa..rl_kfe, rr_haa..rr_kfe].
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence, Tuple, Union

import numpy as np
import yaml

LEG_NAMES: Tuple[str, ...] = ("fl", "fr", "rl", "rr")
LEG_SIGNS: Tuple[Tuple[int, int], ...] = (
    (+1, +1),  # 0: fl (front-left)
    (+1, -1),  # 1: fr (front-right)
    (-1, +1),  # 2: rl (rear-left)
    (-1, -1),  # 3: rr (rear-right)
)
CANONICAL_JOINTS: Tuple[str, ...] = (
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

_WORKSPACE_MARGIN: float = 1e-4
_DEADZONE_D_MIN: float = 1e-4
_Z_GUARD_MIN: float = -1e-4


@dataclass(frozen=True)
class RobotGeometry:
    """Locked Dingo-X kinematic geometry and joint limits (SI units: m, rad, N*m, rad/s)."""

    l_body_x: float = 0.2233
    w_body_y: float = 0.1220
    l1: float = 0.0520
    l2: float = 0.1300
    l3: float = 0.1381
    r_foot: float = 0.0140
    h_nom: float = 0.2150
    haa_limits: Tuple[float, float] = (-0.61, 0.61)
    hfe_limits: Tuple[float, float] = (-0.70, 1.57)
    kfe_limits: Tuple[float, float] = (-2.53, -0.52)
    effort_limit: float = 3.68
    velocity_limit: float = 7.87
    h_crouch: float = 0.1450

    @classmethod
    def from_yaml(cls, path: Union[str, Path]) -> "RobotGeometry":
        """Load geometry and joint limits from `cad/specs/dingo_x_cad_params.yaml`."""
        with open(Path(path), "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)

        geom = data["geometry"]
        joints = data["joints"]
        haa = joints["haa"]
        hfe = joints["hfe"]
        kfe = joints["kfe"]

        return cls(
            l_body_x=float(geom["L_body_x"]),
            w_body_y=float(geom["W_body_y"]),
            l1=float(geom["L1_hip"]),
            l2=float(geom["L2_thigh"]),
            l3=float(geom["L3_shin"]),
            r_foot=float(geom["r_foot"]),
            h_nom=float(geom["H_nom"]),
            haa_limits=(float(haa["lower_rad"]), float(haa["upper_rad"])),
            hfe_limits=(float(hfe["lower_rad"]), float(hfe["upper_rad"])),
            kfe_limits=(float(kfe["lower_rad"]), float(kfe["upper_rad"])),
            effort_limit=float(haa["effort_limit_nm"]),
            velocity_limit=float(haa["velocity_limit_rads"]),
            h_crouch=float(geom.get("H_crouch", 0.1450)),
        )


@dataclass(frozen=True)
class BodyPose:
    """Desired body pose command matching `quadruped_interfaces/msg/BodyPoseCmd`."""

    x_offset: float = 0.0
    y_offset: float = 0.0
    z_height: float = 0.2150
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


class LegKinematics:
    """Exact closed-form 3-DOF leg FK, IK, Jacobian, and SE(3) body-pose solver."""

    def __init__(self, geometry: Optional[RobotGeometry] = None) -> None:
        self.geometry: RobotGeometry = geometry if geometry is not None else RobotGeometry()

    @staticmethod
    def _validate_leg_idx(leg_idx: int) -> Tuple[int, int]:
        if not isinstance(leg_idx, (int, np.integer)) or leg_idx < 0 or leg_idx >= 4:
            raise ValueError(f"leg_idx must be an integer in 0..3, got {leg_idx!r}")
        return LEG_SIGNS[int(leg_idx)]

    @staticmethod
    def _validate_vec3(vec: Sequence[float] | np.ndarray, name: str) -> np.ndarray:
        arr = np.asarray(vec, dtype=float)
        if arr.shape != (3,):
            raise ValueError(f"{name} must have shape (3,), got {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ValueError(f"{name} contains non-finite values (NaN/Inf): {arr}")
        return arr

    def hip_origin(self, leg_idx: int) -> np.ndarray:
        """Return HAA pivot position `[x, y, z]` in `base_link` frame (m)."""
        x_sign, y_sign = self._validate_leg_idx(leg_idx)
        return np.array(
            [
                x_sign * 0.5 * self.geometry.l_body_x,
                y_sign * 0.5 * self.geometry.w_body_y,
                0.0,
            ],
            dtype=float,
        )

    def nominal_foot_hip(self, leg_idx: int) -> np.ndarray:
        """Return nominal standing foot sphere center in hip frame (m)."""
        _, y_sign = self._validate_leg_idx(leg_idx)
        return np.array(
            [
                0.0,
                y_sign * self.geometry.l1,
                -(self.geometry.h_nom - self.geometry.r_foot),
            ],
            dtype=float,
        )

    def nominal_foot_body(self, leg_idx: int) -> np.ndarray:
        """Return nominal standing foot sphere center in `base_link` frame (m)."""
        return self.hip_origin(leg_idx) + self.nominal_foot_hip(leg_idx)

    def nominal_joint_angles(self) -> np.ndarray:
        """Return exact analytical trailing-knee joint angles `[q1, q2, q3]` for `h_nom`."""
        q_nom, _, _ = self.inverse_kinematics(
            self.nominal_foot_hip(0),
            leg_idx=0,
            clamp_workspace=False,
            clamp_limits=False,
        )
        return q_nom

    def forward_kinematics(
        self, q: Sequence[float] | np.ndarray, leg_idx: int
    ) -> np.ndarray:
        """Compute foot sphere center in hip frame (REP-103, HAA=+X, HFE=+Y, KFE=+Y)."""
        _, y_sign = self._validate_leg_idx(leg_idx)
        q_arr = self._validate_vec3(q, "q")
        q1, q2, q3 = float(q_arr[0]), float(q_arr[1]), float(q_arr[2])

        l1_s = y_sign * self.geometry.l1
        l2 = self.geometry.l2
        l3 = self.geometry.l3

        q23 = q2 + q3
        x = -l2 * math.sin(q2) - l3 * math.sin(q23)
        d = l2 * math.cos(q2) + l3 * math.cos(q23)

        c1 = math.cos(q1)
        s1 = math.sin(q1)
        y = l1_s * c1 + d * s1
        z = l1_s * s1 - d * c1
        return np.array([x, y, z], dtype=float)

    def knee_position(
        self, q: Sequence[float] | np.ndarray, leg_idx: int
    ) -> np.ndarray:
        """Compute KFE knee joint position in hip frame (trailing knee has `x < 0`)."""
        _, y_sign = self._validate_leg_idx(leg_idx)
        q_arr = self._validate_vec3(q, "q")
        q1, q2 = float(q_arr[0]), float(q_arr[1])

        l1_s = y_sign * self.geometry.l1
        l2 = self.geometry.l2

        x_k = -l2 * math.sin(q2)
        d_k = l2 * math.cos(q2)
        c1 = math.cos(q1)
        s1 = math.sin(q1)
        y_k = l1_s * c1 + d_k * s1
        z_k = l1_s * s1 - d_k * c1
        return np.array([x_k, y_k, z_k], dtype=float)

    def foot_in_body_frame(
        self, q: Sequence[float] | np.ndarray, leg_idx: int
    ) -> np.ndarray:
        """Compute foot sphere center in `base_link` frame (m)."""
        return self.hip_origin(leg_idx) + self.forward_kinematics(q, leg_idx)

    def inverse_kinematics(
        self,
        p_hip: Sequence[float] | np.ndarray,
        leg_idx: int,
        clamp_workspace: bool = True,
        clamp_limits: bool = True,
    ) -> Tuple[np.ndarray, bool, np.ndarray]:
        """Solve exact analytical trailing-knee ('<<', q3 < 0) 3-DOF inverse kinematics.

        Parameters
        ----------
        p_hip : array_like of shape (3,)
            Desired foot sphere center `[x, y, z]` in hip frame (m).
        leg_idx : int
            Leg index in `{0: fl, 1: fr, 2: rl, 3: rr}`.
        clamp_workspace : bool, default=True
            Project targets outside the reachable annular shell, above hip (`z >= 0`),
            or inside the hip lateral dead-zone (`y^2 + z^2 < l1^2`) onto the valid
            workspace boundary while flagging `is_reachable=False`.
        clamp_limits : bool, default=True
            Clamp `[q1, q2, q3]` to locked ROM limits while flagging `is_reachable=False`.

        Returns
        -------
        q : np.ndarray, shape (3,)
            Joint angles `[q1_haa, q2_hfe, q3_kfe]` in radians.
        is_reachable : bool
            True iff the target was geometrically reachable without workspace or ROM clamping.
        p_achieved : np.ndarray, shape (3,)
            Achieved foot sphere center `forward_kinematics(q, leg_idx)` in hip frame (m).
        """
        _, y_sign = self._validate_leg_idx(leg_idx)
        p = self._validate_vec3(p_hip, "p_hip")
        x, y, z = float(p[0]), float(p[1]), float(p[2])

        l1 = self.geometry.l1
        l1_s = y_sign * l1
        l2 = self.geometry.l2
        l3 = self.geometry.l3
        l1_sq = l1 * l1

        is_reachable = True

        # 1. Guard foot above hip plane (z >= 0)
        if z >= 0.0:
            is_reachable = False
            if clamp_workspace:
                z = _Z_GUARD_MIN

        # 2. Y-Z plane hip lateral offset & dead-zone guard (y^2 + z^2 >= l1^2 + d_min^2)
        rho_sq = y * y + z * z
        min_rho_sq = l1_sq + _DEADZONE_D_MIN * _DEADZONE_D_MIN
        if rho_sq < min_rho_sq:
            is_reachable = False
            if clamp_workspace:
                rho_min = math.sqrt(min_rho_sq)
                rho = math.sqrt(rho_sq)
                if rho > 1e-12:
                    scale = rho_min / rho
                    y *= scale
                    z *= scale
                else:
                    y = l1_s
                    z = -_DEADZONE_D_MIN
                d = _DEADZONE_D_MIN
            else:
                d = math.sqrt(max(rho_sq - l1_sq, 0.0))
        else:
            d = math.sqrt(rho_sq - l1_sq)

        # Exact branch-free HAA solution:
        #   y = l1_s * cos(q1) + d * sin(q1)
        #   z = l1_s * sin(q1) - d * cos(q1)
        if y == 0.0 and z == 0.0:
            q1 = 0.0
        else:
            q1 = math.atan2(d * y + l1_s * z, l1_s * y - d * z)

        # 3. Sagittal (x, d) annular shell guard: [|L3 - L2| + margin, L2 + L3 - margin]
        r_min = abs(l3 - l2) + _WORKSPACE_MARGIN
        r_max = (l2 + l3) - _WORKSPACE_MARGIN
        r = math.hypot(x, d)
        if r > r_max:
            is_reachable = False
            if clamp_workspace:
                scale = r_max / r
                x *= scale
                d *= scale
                r = r_max
        elif r < r_min:
            is_reachable = False
            if clamp_workspace:
                if r > 1e-12:
                    scale = r_min / r
                    x *= scale
                    d *= scale
                else:
                    x = 0.0
                    d = r_min
                r = r_min

        # 4. Closed-form trailing-knee ('<<', q3 < 0) 2-link sagittal IK
        cos_q3 = (r * r - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)
        if cos_q3 > 1.0 or cos_q3 < -1.0:
            is_reachable = False
            cos_q3 = max(-1.0, min(1.0, cos_q3))

        q3 = -math.acos(cos_q3)  # Trailing-knee branch (q3 <= 0)

        # Clamp KFE before solving HFE so over-extended/over-folded targets project
        # radially onto the reachable arc without spurious sagittal X-kick.
        if clamp_limits:
            kfe_lo, kfe_hi = self.geometry.kfe_limits
            if q3 < kfe_lo:
                q3 = kfe_lo
                is_reachable = False
            elif q3 > kfe_hi:
                q3 = kfe_hi
                is_reachable = False

        k1 = l2 + l3 * math.cos(q3)
        k2 = l3 * math.sin(q3)
        q2 = math.atan2(-x * k1 - d * k2, d * k1 - x * k2)

        q = np.array([q1, q2, q3], dtype=float)

        # 5. Locked ROM limit clamping
        if clamp_limits:
            limits = (
                self.geometry.haa_limits,
                self.geometry.hfe_limits,
                self.geometry.kfe_limits,
            )
            for idx, (lo, hi) in enumerate(limits):
                if q[idx] < lo:
                    q[idx] = lo
                    is_reachable = False
                elif q[idx] > hi:
                    q[idx] = hi
                    is_reachable = False

        p_achieved = self.forward_kinematics(q, leg_idx)
        return q, is_reachable, p_achieved

    def jacobian(
        self, q: Sequence[float] | np.ndarray, leg_idx: int
    ) -> np.ndarray:
        """Compute exact 3x3 analytical Jacobian `dp_hip / dq` in hip frame."""
        _, y_sign = self._validate_leg_idx(leg_idx)
        q_arr = self._validate_vec3(q, "q")
        q1, q2, q3 = float(q_arr[0]), float(q_arr[1]), float(q_arr[2])

        l1_s = y_sign * self.geometry.l1
        l2 = self.geometry.l2
        l3 = self.geometry.l3

        s1, c1 = math.sin(q1), math.cos(q1)
        s2, c2 = math.sin(q2), math.cos(q2)
        q23 = q2 + q3
        s23, c23 = math.sin(q23), math.cos(q23)

        x = -l2 * s2 - l3 * s23
        d = l2 * c2 + l3 * c23
        y = l1_s * c1 + d * s1
        z = l1_s * s1 - d * c1

        return np.array(
            [
                [0.0, -d, -l3 * c23],
                [-z, x * s1, -l3 * s23 * s1],
                [y, -x * c1, l3 * s23 * c1],
            ],
            dtype=float,
        )

    @staticmethod
    def rotation_matrix_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
        """Compute ZYX Euler rotation matrix `Rz(yaw) @ Ry(pitch) @ Rx(roll)`."""
        if not (math.isfinite(roll) and math.isfinite(pitch) and math.isfinite(yaw)):
            raise ValueError("roll, pitch, yaw must be finite numbers.")

        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=float,
        )

    def body_pose_to_hip_targets(
        self,
        foot_positions_body: Sequence[Sequence[float]] | np.ndarray,
        body_pose: Optional[BodyPose] = None,
    ) -> np.ndarray:
        """Transform nominal body-frame foot targets `(4, 3)` into hip-frame targets `(4, 3)`.

        Implements Section 5.5 exact incremental height rule (`dz = body_pose.z_height - h_nom`):
            `p_body_corr = R.T @ (p_foot_nom - [x_offset, y_offset, dz])`
            `p_hip = p_body_corr - hip_origin(leg_idx)`
        """
        feet = np.asarray(foot_positions_body, dtype=float)
        if feet.shape != (4, 3):
            raise ValueError(f"foot_positions_body must have shape (4, 3), got {feet.shape}")
        if not np.all(np.isfinite(feet)):
            raise ValueError("foot_positions_body contains non-finite values (NaN/Inf).")

        pose = body_pose if body_pose is not None else BodyPose(z_height=self.geometry.h_nom)
        dz = pose.z_height - self.geometry.h_nom
        offset = np.array([pose.x_offset, pose.y_offset, dz], dtype=float)
        if not np.all(np.isfinite(offset)):
            raise ValueError("BodyPose translation fields must be finite.")

        rot_t = self.rotation_matrix_zyx(pose.roll, pose.pitch, pose.yaw).T

        hip_targets = np.empty((4, 3), dtype=float)
        for leg_idx in range(4):
            p_body_corr = rot_t @ (feet[leg_idx] - offset)
            hip_targets[leg_idx] = p_body_corr - self.hip_origin(leg_idx)
        return hip_targets

    def solve_all_legs(
        self,
        foot_positions_body: Sequence[Sequence[float]] | np.ndarray,
        body_pose: Optional[BodyPose] = None,
        clamp_workspace: bool = True,
        clamp_limits: bool = True,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Solve 12-DOF canonical IK for all four legs given body-frame foot targets and pose.

        Returns
        -------
        q_12 : np.ndarray, shape (12,)
            Joint angles in canonical order (`CANONICAL_JOINTS`).
        reachable_4 : np.ndarray, shape (4,), dtype=bool
            Per-leg reachability flags in `[fl, fr, rl, rr]` order.
        foot_hip_4x3 : np.ndarray, shape (4, 3)
            Achieved foot sphere centers in each leg's hip frame (m).
        """
        hip_targets = self.body_pose_to_hip_targets(foot_positions_body, body_pose=body_pose)
        q_12 = np.empty(12, dtype=float)
        reachable_4 = np.empty(4, dtype=bool)
        foot_hip_4x3 = np.empty((4, 3), dtype=float)

        for leg_idx in range(4):
            q_leg, ok, p_ach = self.inverse_kinematics(
                hip_targets[leg_idx],
                leg_idx=leg_idx,
                clamp_workspace=clamp_workspace,
                clamp_limits=clamp_limits,
            )
            q_12[3 * leg_idx : 3 * leg_idx + 3] = q_leg
            reachable_4[leg_idx] = ok
            foot_hip_4x3[leg_idx] = p_ach

        return q_12, reachable_4, foot_hip_4x3
