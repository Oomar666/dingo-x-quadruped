#!/usr/bin/env python3
"""Phase 4 URDF & SDF Validation Suite for Dingo-X 12-DOF Quadruped.

Validates all 4 xacro configurations (enable_payload in [false, true] x
use_sim in [true, false]) against docs/ARCHITECTURE_CONTRACT.md and
cad/specs/dingo_x_cad_params.yaml:

  1. Xacro expansion (exit code 0, valid XML, robot name == 'dingo_x')
  2. check_urdf verification (when installed on PATH)
  3. Exact 18-link hierarchy & 17-joint topology (12 revolute + 5 fixed)
  4. Joint parent/child, origin XYZ/RPY, axis, ROM limits, effort, velocity,
     damping, friction, and fixed-joint preservation tags
  5. Link masses, CoMs (including mirrored hip CoM), total robot mass
     (2.930 kg nominal / 3.180 kg gross within 1e-4 kg), and 3x3 inertia
     tensor physical validity (symmetry, strict positive-definiteness,
     strict triangle inequality) for all 18 links
  6. Forward kinematics computed DIRECTLY from parsed URDF joint origins
     and axes at zero pose q=[0,0,0] and nominal trailing-knee pose
     q_nom=[0.0, +0.7503, -1.4470]
  7. Visual STL mesh existence, non-empty binary STL structural validity,
     and left/right mirror symmetry (FL vs FR, RL vs RR within 0.5 mm)
  8. <ros2_control> canonical 12-joint ordering, command/state interfaces,
     and sim vs hardware plugin selection
  9. Gazebo Fortress SDF conversion (ign sdf -p / gz sdf -p) on use_sim=true
     verifying imu_link & 4 foot_links survived without lumping, all 4 foot
     contact sensors bind to existing collisions in the converted SDF,
     imu_sensor is 200 Hz on /imu/data_raw, and GazeboSimROS2ControlPlugin
     is present

Writes a structured JSON report to docs/validation/phase4_urdf_report.json
and exits 0 only when all required checks pass across all 4 configurations.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import yaml

try:
    from ament_index_python.packages import (
        PackageNotFoundError,
        get_package_share_directory,
    )

    HAS_AMENT_INDEX = True
except ImportError:
    HAS_AMENT_INDEX = False
    PackageNotFoundError = Exception  # type: ignore[misc, assignment]


# =============================================================================
# Locked Contract Constants (ARCHITECTURE_CONTRACT.md & dingo_x_cad_params.yaml)
# =============================================================================

LEGS: Tuple[str, ...] = ("fl", "fr", "rl", "rr")

LEG_SIGNS: Dict[str, Tuple[int, int]] = {
    "fl": (+1, +1),
    "fr": (+1, -1),
    "rl": (-1, +1),
    "rr": (-1, -1),
}

CANONICAL_12_JOINTS: List[str] = [
    f"{leg}_{j}_joint" for leg in LEGS for j in ("haa", "hfe", "kfe")
]

EXPECTED_FIXED_JOINTS: List[str] = ["imu_joint"] + [
    f"{leg}_foot_joint" for leg in LEGS
]

EXPECTED_18_LINKS: List[str] = ["base_link", "imu_link"] + [
    f"{leg}_{part}_link"
    for leg in LEGS
    for part in ("hip", "thigh", "shin", "foot")
]

CONFIG_MATRIX: List[Tuple[str, bool, bool]] = [
    ("nominal_sim", False, True),
    ("nominal_hw", False, False),
    ("payload_sim", True, True),
    ("payload_hw", True, False),
]

# Geometry & Pose Contract
L_HALF_X = 0.11165
W_HALF_Y = 0.0610
L1_HIP = 0.0520
L2_THIGH = 0.1300
L3_SHIN = 0.1381
R_FOOT = 0.0140
IMU_Z = 0.0240

Q_ZERO = (0.0, 0.0, 0.0)
Q_NOM = (0.0, 0.7503, -1.4470)

# Joint ROM & Dynamics Contract
JOINT_SPECS: Dict[str, Dict[str, Any]] = {
    "haa": {
        "axis": np.array([1.0, 0.0, 0.0]),
        "lower": -0.61,
        "upper": +0.61,
        "effort": 3.68,
        "velocity": 7.87,
        "damping": 0.08,
        "friction": 0.05,
    },
    "hfe": {
        "axis": np.array([0.0, 1.0, 0.0]),
        "lower": -0.70,
        "upper": +1.57,
        "effort": 3.68,
        "velocity": 7.87,
        "damping": 0.08,
        "friction": 0.05,
    },
    "kfe": {
        "axis": np.array([0.0, 1.0, 0.0]),
        "lower": -2.53,
        "upper": -0.52,
        "effort": 3.68,
        "velocity": 7.87,
        "damping": 0.08,
        "friction": 0.05,
    },
}

# Tolerances
TOL_ORIGIN = 1e-4
TOL_RPY = 1e-4
TOL_AXIS = 1e-6
TOL_ROM = 1.5e-3  # Accommodates both 2-dec contract (1.57/-2.53) & 4-dec YAML (1.5708/-2.5308)
TOL_DYNAMICS = 1e-3
TOL_MASS = 1e-4
TOL_TOTAL_MASS = 1e-4
TOL_COM = 1e-4
TOL_INERTIA_BASE = 5e-6
TOL_INERTIA_LEG = 2e-6
TOL_INERTIA_FOOT = 1e-7
TOL_FK_ZERO = 1e-4
TOL_FK_NOM = 2e-4
TOL_MESH_SYM = 5e-4  # 0.5 mm

STL_TRIANGLE_DTYPE = np.dtype(
    [
        ("normal", "<f4", (3,)),
        ("v1", "<f4", (3,)),
        ("v2", "<f4", (3,)),
        ("v3", "<f4", (3,)),
        ("attr", "<u2"),
    ]
)


# =============================================================================
# Data Structures
# =============================================================================


@dataclass
class CheckResult:
    name: str
    status: str  # "PASS", "FAIL", "SKIP"
    detail: str
    data: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "name": self.name,
            "status": self.status,
            "detail": self.detail,
        }
        if self.data:
            out["data"] = self.data
        return out


# =============================================================================
# Math / XML / STL Helpers
# =============================================================================


def parse_vec3(text: Optional[str], default: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.array(default, dtype=np.float64)
    parts = text.strip().split()
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got '{text}'")
    return np.array([float(x) for x in parts], dtype=np.float64)


def parse_origin(elem: Optional[ET.Element]) -> Tuple[np.ndarray, np.ndarray]:
    if elem is None:
        return np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
    xyz = parse_vec3(elem.attrib.get("xyz"))
    rpy = parse_vec3(elem.attrib.get("rpy"))
    return xyz, rpy


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """URDF fixed-axis X-Y-Z (intrinsic Z-Y-X) rotation matrix Rz(y) @ Ry(p) @ Rx(r)."""
    r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def axis_angle_to_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation matrix about unit axis by angle (rad)."""
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12:
        raise ValueError(f"Zero-norm rotation axis: {axis}")
    u = axis / norm
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])
    c = math.cos(angle)
    s = math.sin(angle)
    omc = 1.0 - c
    return np.array(
        [
            [c + ux * ux * omc, ux * uy * omc - uz * s, ux * uz * omc + uy * s],
            [uy * ux * omc + uz * s, c + uy * uy * omc, uy * uz * omc - ux * s],
            [uz * ux * omc - uy * s, uz * uy * omc + ux * s, c + uz * uz * omc],
        ],
        dtype=np.float64,
    )


def make_se3(rot: np.ndarray, trans: np.ndarray) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = rot
    t[:3, 3] = trans
    return t


def resolve_package_uri(uri: str, workspace: Path) -> Tuple[Optional[Path], str]:
    """Resolve package://<pkg>/<relpath> to disk path, preferring ament_index."""
    if not uri.startswith("package://"):
        return None, f"URI does not start with 'package://': {uri}"
    rest = uri[len("package://") :]
    if "/" not in rest:
        return None, f"Malformed package URI: {uri}"
    pkg, rel = rest.split("/", 1)

    if HAS_AMENT_INDEX:
        try:
            share_dir = Path(get_package_share_directory(pkg))
            candidate = share_dir / rel
            if candidate.exists():
                return candidate, "ament_index"
            src_candidate = workspace / "src" / pkg / rel
            if src_candidate.exists():
                return (
                    None,
                    f"Exists in src ({src_candidate}) but missing from installed share ({candidate}); "
                    f"check CMakeLists.txt install rules",
                )
            return None, f"Not found in installed share ({candidate}) or src ({src_candidate})"
        except PackageNotFoundError:
            pass

    src_candidate = workspace / "src" / pkg / rel
    if src_candidate.exists():
        return src_candidate, "workspace_src_fallback"
    return None, f"Not found at {src_candidate} (and package '{pkg}' not in ament_index)"


def read_binary_stl_vertices(path: Path) -> Tuple[Optional[np.ndarray], int, str]:
    """Validate non-empty binary STL structure and return (N, 3) float64 vertices."""
    try:
        raw = path.read_bytes()
    except OSError as exc:
        return None, 0, f"Could not read file: {exc}"

    fsize = len(raw)
    if fsize < 84:
        return None, 0, f"File too small ({fsize} bytes < 84-byte binary STL header)"

    (n_tri,) = struct.unpack("<I", raw[80:84])
    if n_tri == 0:
        return None, 0, "Binary STL has 0 triangles"

    expected_size = 84 + 50 * n_tri
    if fsize != expected_size:
        prefix = raw[:20].decode("ascii", errors="replace").strip()
        return (
            None,
            int(n_tri),
            f"Not a valid binary STL: size={fsize} != 84+50*{n_tri}={expected_size} "
            f"(header starts with '{prefix}')",
        )

    data = np.frombuffer(raw[84:], dtype=STL_TRIANGLE_DTYPE)
    verts = np.concatenate([data["v1"], data["v2"], data["v3"]], axis=0).astype(
        np.float64
    )
    if not np.all(np.isfinite(verts)):
        return None, int(n_tri), "STL contains NaN or Inf vertices"
    return verts, int(n_tri), "ok"


def find_sdf_cli() -> Optional[List[str]]:
    """Locate Gazebo Fortress SDF CLI (`ign sdf -p` preferred, `gz sdf -p` fallback)."""
    for bin_name in ("ign", "gz"):
        exe = shutil.which(bin_name)
        if exe:
            try:
                res = subprocess.run(
                    [exe, "sdf", "--help"],
                    capture_output=True,
                    text=True,
                    timeout=10,
                )
                if res.returncode == 0:
                    return [exe, "sdf", "-p"]
            except (OSError, subprocess.SubprocessError):
                continue
    return None


# =============================================================================
# Core Validation Checks (Per Configuration)
# =============================================================================


def load_spec_yaml(spec_path: Path) -> Dict[str, Any]:
    with spec_path.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def expand_xacro(
    xacro_path: Path, enable_payload: bool, use_sim: bool
) -> Tuple[Optional[str], Optional[ET.Element], CheckResult]:
    xacro_exe = shutil.which("xacro")
    if not xacro_exe:
        return (
            None,
            None,
            CheckResult(
                "xacro_expand",
                "FAIL",
                "'xacro' executable not found on PATH (source /opt/ros/humble/setup.bash)",
            ),
        )
    if not xacro_path.exists():
        return (
            None,
            None,
            CheckResult("xacro_expand", "FAIL", f"Xacro file not found: {xacro_path}"),
        )

    cmd = [
        xacro_exe,
        str(xacro_path),
        f"enable_payload:={'true' if enable_payload else 'false'}",
        f"use_sim:={'true' if use_sim else 'false'}",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout).strip()
        return (
            None,
            None,
            CheckResult(
                "xacro_expand",
                "FAIL",
                f"xacro exited with code {proc.returncode}: {err[:400]}",
                {"cmd": cmd, "returncode": proc.returncode},
            ),
        )

    urdf_xml = proc.stdout
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as exc:
        return (
            urdf_xml,
            None,
            CheckResult("xacro_expand", "FAIL", f"Invalid URDF XML: {exc}"),
        )

    robot_name = root.attrib.get("name", "")
    if root.tag != "robot" or robot_name != "dingo_x":
        return (
            urdf_xml,
            root,
            CheckResult(
                "xacro_expand",
                "FAIL",
                f"Expected <robot name='dingo_x'>, got <{root.tag} name='{robot_name}'>",
            ),
        )

    return (
        urdf_xml,
        root,
        CheckResult(
            "xacro_expand",
            "PASS",
            f"Expanded cleanly ({len(urdf_xml)} bytes, robot='{robot_name}')",
            {"bytes": len(urdf_xml), "robot_name": robot_name},
        ),
    )


def run_check_urdf(urdf_xml: str) -> CheckResult:
    exe = shutil.which("check_urdf")
    if not exe:
        return CheckResult(
            "check_urdf",
            "SKIP",
            "'check_urdf' not found on PATH",
        )
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=True) as tmp:
        tmp.write(urdf_xml)
        tmp.flush()
        proc = subprocess.run(
            [exe, tmp.name], capture_output=True, text=True, timeout=20
        )
    combined = (proc.stdout + "\n" + proc.stderr).strip()
    if proc.returncode != 0 or "Successfully Parsed XML" not in proc.stdout:
        return CheckResult(
            "check_urdf",
            "FAIL",
            f"check_urdf failed (rc={proc.returncode}): {combined[:400]}",
            {"returncode": proc.returncode},
        )
    return CheckResult(
        "check_urdf",
        "PASS",
        "check_urdf exited 0 ('Successfully Parsed XML')",
    )


def check_links_and_joints_topology(root: ET.Element) -> CheckResult:
    link_elems = root.findall("link")
    joint_elems = root.findall("joint")

    link_names = [e.attrib.get("name", "") for e in link_elems]
    joint_names = [e.attrib.get("name", "") for e in joint_elems]

    errors: List[str] = []

    if len(link_names) != len(set(link_names)):
        errors.append(f"Duplicate link names detected: {link_names}")
    if len(joint_names) != len(set(joint_names)):
        errors.append(f"Duplicate joint names detected: {joint_names}")

    missing_links = sorted(set(EXPECTED_18_LINKS) - set(link_names))
    extra_links = sorted(set(link_names) - set(EXPECTED_18_LINKS))
    if missing_links:
        errors.append(f"Missing links: {missing_links}")
    if extra_links:
        errors.append(f"Unexpected extra links: {extra_links}")

    rev_joints = [
        e.attrib.get("name", "")
        for e in joint_elems
        if e.attrib.get("type") == "revolute"
    ]
    fixed_joints = [
        e.attrib.get("name", "")
        for e in joint_elems
        if e.attrib.get("type") == "fixed"
    ]
    other_joints = [
        (e.attrib.get("name", ""), e.attrib.get("type"))
        for e in joint_elems
        if e.attrib.get("type") not in ("revolute", "fixed")
    ]

    if other_joints:
        errors.append(f"Unexpected joint types: {other_joints}")

    missing_rev = sorted(set(CANONICAL_12_JOINTS) - set(rev_joints))
    extra_rev = sorted(set(rev_joints) - set(CANONICAL_12_JOINTS))
    if missing_rev:
        errors.append(f"Missing revolute joints: {missing_rev}")
    if extra_rev:
        errors.append(f"Unexpected revolute joints: {extra_rev}")

    missing_fixed = sorted(set(EXPECTED_FIXED_JOINTS) - set(fixed_joints))
    extra_fixed = sorted(set(fixed_joints) - set(EXPECTED_FIXED_JOINTS))
    if missing_fixed:
        errors.append(f"Missing fixed joints: {missing_fixed}")
    if extra_fixed:
        errors.append(f"Unexpected fixed joints: {extra_fixed}")

    if errors:
        return CheckResult("topology_18links_17joints", "FAIL", "; ".join(errors))
    return CheckResult(
        "topology_18links_17joints",
        "PASS",
        "Exact 18 links, 12 revolute joints, 5 fixed joints verified",
        {
            "links": len(link_names),
            "revolute_joints": len(rev_joints),
            "fixed_joints": len(fixed_joints),
        },
    )


def check_joint_parameters(root: ET.Element) -> CheckResult:
    joints = {e.attrib.get("name", ""): e for e in root.findall("joint")}
    errors: List[str] = []

    def verify_joint(
        jname: str,
        jtype: str,
        parent: str,
        child: str,
        exp_xyz: Tuple[float, float, float],
        exp_rpy: Tuple[float, float, float],
        spec: Optional[Dict[str, Any]] = None,
    ) -> None:
        je = joints.get(jname)
        if je is None:
            errors.append(f"{jname}: missing")
            return
        if je.attrib.get("type") != jtype:
            errors.append(f"{jname}: type={je.attrib.get('type')} != {jtype}")

        p_el = je.find("parent")
        c_el = je.find("child")
        got_p = p_el.attrib.get("link") if p_el is not None else None
        got_c = c_el.attrib.get("link") if c_el is not None else None
        if got_p != parent:
            errors.append(f"{jname}: parent='{got_p}' != '{parent}'")
        if got_c != child:
            errors.append(f"{jname}: child='{got_c}' != '{child}'")

        xyz, rpy = parse_origin(je.find("origin"))
        exp_xyz_a = np.array(exp_xyz, dtype=np.float64)
        exp_rpy_a = np.array(exp_rpy, dtype=np.float64)
        if not np.allclose(xyz, exp_xyz_a, atol=TOL_ORIGIN):
            errors.append(
                f"{jname}: origin xyz={xyz.tolist()} != {exp_xyz_a.tolist()}"
            )
        if not np.allclose(rpy, exp_rpy_a, atol=TOL_RPY):
            errors.append(
                f"{jname}: origin rpy={rpy.tolist()} != {exp_rpy_a.tolist()}"
            )

        if spec is not None:
            axis_el = je.find("axis")
            if axis_el is None or "xyz" not in axis_el.attrib:
                errors.append(f"{jname}: missing <axis xyz='...'/>")
            else:
                axis = parse_vec3(axis_el.attrib["xyz"])
                if not np.allclose(axis, spec["axis"], atol=TOL_AXIS):
                    errors.append(
                        f"{jname}: axis={axis.tolist()} != {spec['axis'].tolist()}"
                    )

            lim_el = je.find("limit")
            if lim_el is None:
                errors.append(f"{jname}: missing <limit>")
            else:
                for attr, exp_val, tol in (
                    ("lower", spec["lower"], TOL_ROM),
                    ("upper", spec["upper"], TOL_ROM),
                    ("effort", spec["effort"], TOL_DYNAMICS),
                    ("velocity", spec["velocity"], TOL_DYNAMICS),
                ):
                    if attr not in lim_el.attrib:
                        errors.append(f"{jname}: missing limit/@{attr}")
                    else:
                        val = float(lim_el.attrib[attr])
                        if abs(val - exp_val) > tol:
                            errors.append(
                                f"{jname}: limit {attr}={val} != {exp_val} (tol={tol})"
                            )

            dyn_el = je.find("dynamics")
            if dyn_el is None:
                errors.append(f"{jname}: missing <dynamics>")
            else:
                for attr, exp_val in (
                    ("damping", spec["damping"]),
                    ("friction", spec["friction"]),
                ):
                    if attr not in dyn_el.attrib:
                        errors.append(f"{jname}: missing dynamics/@{attr}")
                    else:
                        val = float(dyn_el.attrib[attr])
                        if abs(val - exp_val) > TOL_DYNAMICS:
                            errors.append(
                                f"{jname}: dynamics {attr}={val} != {exp_val}"
                            )

    verify_joint(
        "imu_joint", "fixed", "base_link", "imu_link", (0.0, 0.0, IMU_Z), (0.0, 0.0, 0.0)
    )
    for leg in LEGS:
        xs, ys = LEG_SIGNS[leg]
        verify_joint(
            f"{leg}_haa_joint",
            "revolute",
            "base_link",
            f"{leg}_hip_link",
            (xs * L_HALF_X, ys * W_HALF_Y, 0.0),
            (0.0, 0.0, 0.0),
            JOINT_SPECS["haa"],
        )
        verify_joint(
            f"{leg}_hfe_joint",
            "revolute",
            f"{leg}_hip_link",
            f"{leg}_thigh_link",
            (0.0, ys * L1_HIP, 0.0),
            (0.0, 0.0, 0.0),
            JOINT_SPECS["hfe"],
        )
        verify_joint(
            f"{leg}_kfe_joint",
            "revolute",
            f"{leg}_thigh_link",
            f"{leg}_shin_link",
            (0.0, 0.0, -L2_THIGH),
            (0.0, 0.0, 0.0),
            JOINT_SPECS["kfe"],
        )
        verify_joint(
            f"{leg}_foot_joint",
            "fixed",
            f"{leg}_shin_link",
            f"{leg}_foot_link",
            (0.0, 0.0, -L3_SHIN),
            (0.0, 0.0, 0.0),
        )

    if errors:
        return CheckResult(
            "joint_parameters",
            "FAIL",
            f"{len(errors)} mismatch(es): " + "; ".join(errors[:8]),
            {"error_count": len(errors), "errors": errors},
        )
    return CheckResult(
        "joint_parameters",
        "PASS",
        "All 17 joints match contract parent/child, origin, axis, ROM, effort, velocity, damping, friction",
    )


def check_inertials_and_masses(
    root: ET.Element, enable_payload: bool, spec: Dict[str, Any]
) -> CheckResult:
    links = {e.attrib.get("name", ""): e for e in root.findall("link")}
    in_spec = spec["inertials"]
    base_key = (
        "base_link_gross_with_payload" if enable_payload else "base_link_nominal"
    )
    expected_total_mass = (
        float(in_spec["gross_with_payload_total_mass_kg"])
        if enable_payload
        else float(in_spec["nominal_total_mass_kg"])
    )

    errors: List[str] = []
    total_mass = 0.0
    link_report: Dict[str, Any] = {}

    def expected_for_link(name: str) -> Optional[Tuple[float, np.ndarray, Dict[str, float], float]]:
        if name == "base_link":
            b = in_spec[base_key]
            return (
                float(b["mass_kg"]),
                np.array(b["com_m"], dtype=np.float64),
                {k: float(v) for k, v in b["inertia_kg_m2"].items()},
                TOL_INERTIA_BASE,
            )
        if name == "imu_link":
            return None  # Tiny non-zero dummy inertial; checked separately
        for leg in LEGS:
            _, ys = LEG_SIGNS[leg]
            if name == f"{leg}_hip_link":
                h = in_spec["hip_link"]
                com = np.array(
                    [float(h["com_m"][0]), ys * abs(float(h["com_m"][1])), float(h["com_m"][2])],
                    dtype=np.float64,
                )
                return (
                    float(h["mass_kg"]),
                    com,
                    {k: float(v) for k, v in h["inertia_kg_m2"].items()},
                    TOL_INERTIA_LEG,
                )
            if name == f"{leg}_thigh_link":
                t = in_spec["thigh_link"]
                return (
                    float(t["mass_kg"]),
                    np.array(t["com_m"], dtype=np.float64),
                    {k: float(v) for k, v in t["inertia_kg_m2"].items()},
                    TOL_INERTIA_LEG,
                )
            if name == f"{leg}_shin_link":
                s = in_spec["shin_link"]
                return (
                    float(s["mass_kg"]),
                    np.array(s["com_m"], dtype=np.float64),
                    {k: float(v) for k, v in s["inertia_kg_m2"].items()},
                    TOL_INERTIA_LEG,
                )
            if name == f"{leg}_foot_link":
                f = in_spec["foot_link"]
                return (
                    float(f["mass_kg"]),
                    np.array(f["com_m"], dtype=np.float64),
                    {k: float(v) for k, v in f["inertia_kg_m2"].items()},
                    TOL_INERTIA_FOOT,
                )
        return None

    for lname in EXPECTED_18_LINKS:
        le = links.get(lname)
        if le is None:
            errors.append(f"{lname}: link missing")
            continue
        inert = le.find("inertial")
        if inert is None:
            errors.append(f"{lname}: missing <inertial>")
            continue

        mass_el = inert.find("mass")
        iner_el = inert.find("inertia")
        if mass_el is None or "value" not in mass_el.attrib:
            errors.append(f"{lname}: missing <mass value='...'/>")
            continue
        if iner_el is None:
            errors.append(f"{lname}: missing <inertia>")
            continue

        mass = float(mass_el.attrib["value"])
        com, rpy = parse_origin(inert.find("origin"))
        total_mass += mass

        if not np.allclose(rpy, np.zeros(3), atol=TOL_RPY):
            errors.append(f"{lname}: inertial origin rpy={rpy.tolist()} != [0,0,0]")

        try:
            ixx = float(iner_el.attrib["ixx"])
            ixy = float(iner_el.attrib["ixy"])
            ixz = float(iner_el.attrib["ixz"])
            iyy = float(iner_el.attrib["iyy"])
            iyz = float(iner_el.attrib["iyz"])
            izz = float(iner_el.attrib["izz"])
        except (KeyError, ValueError) as exc:
            errors.append(f"{lname}: malformed inertia attributes ({exc})")
            continue

        mat = np.array(
            [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64
        )
        if not np.all(np.isfinite(mat)):
            errors.append(f"{lname}: non-finite inertia tensor")
            continue

        # 1) Symmetry
        is_sym = bool(np.allclose(mat, mat.T, atol=1e-15))
        # 2) Positive-definiteness & 3) Triangle inequality
        eigvals = np.sort(np.linalg.eigvalsh(mat))
        is_pd = bool(eigvals[0] > 0.0)
        tri_ok = bool((eigvals[0] + eigvals[1]) > eigvals[2])

        if not is_sym:
            errors.append(f"{lname}: inertia tensor not symmetric")
        if not is_pd:
            errors.append(
                f"{lname}: inertia NOT strictly positive-definite (eigvals={eigvals.tolist()})"
            )
        if not tri_ok:
            errors.append(
                f"{lname}: inertia violates triangle inequality e0+e1>e2 (eigvals={eigvals.tolist()})"
            )

        if mass <= 0.0:
            errors.append(f"{lname}: mass={mass} must be > 0")

        exp = expected_for_link(lname)
        if exp is None and lname == "imu_link":
            if mass > 1e-3:
                errors.append(f"imu_link: dummy mass={mass} kg too large (> 1e-3 kg)")
            if not np.allclose(com, np.zeros(3), atol=TOL_COM):
                errors.append(f"imu_link: CoM={com.tolist()} != [0,0,0]")
        elif exp is not None:
            exp_mass, exp_com, exp_I, tol_I = exp
            if abs(mass - exp_mass) > TOL_MASS:
                errors.append(f"{lname}: mass={mass} != {exp_mass}")
            if not np.allclose(com, exp_com, atol=TOL_COM):
                errors.append(
                    f"{lname}: CoM={np.round(com, 6).tolist()} != {np.round(exp_com, 6).tolist()}"
                )
            for key, got_v in (
                ("ixx", ixx),
                ("ixy", ixy),
                ("ixz", ixz),
                ("iyy", iyy),
                ("iyz", iyz),
                ("izz", izz),
            ):
                exp_v = exp_I[key]
                if abs(got_v - exp_v) > tol_I:
                    errors.append(
                        f"{lname}: {key}={got_v:.8g} != {exp_v:.8g} (tol={tol_I})"
                    )

        link_report[lname] = {
            "mass_kg": mass,
            "com_m": [round(float(c), 6) for c in com],
            "eigvals": [float(e) for e in eigvals],
            "spd": is_pd,
            "triangle_ok": tri_ok,
        }

    mass_err = abs(total_mass - expected_total_mass)
    if mass_err > TOL_TOTAL_MASS + 1e-9:
        errors.append(
            f"Total robot mass={total_mass:.6f} kg != {expected_total_mass:.6f} kg "
            f"(err={mass_err:.6f} > {TOL_TOTAL_MASS})"
        )

    if errors:
        return CheckResult(
            "inertials_and_masses",
            "FAIL",
            f"total_mass={total_mass:.5f} kg; {len(errors)} error(s): "
            + "; ".join(errors[:6]),
            {
                "total_mass_kg": round(total_mass, 6),
                "expected_total_mass_kg": expected_total_mass,
                "errors": errors,
            },
        )
    return CheckResult(
        "inertials_and_masses",
        "PASS",
        f"Total mass={total_mass:.5f} kg (target {expected_total_mass:.3f} kg); "
        f"all 18 link masses, CoMs, SPD & triangle-inequality tensors verified",
        {
            "total_mass_kg": round(total_mass, 6),
            "expected_total_mass_kg": expected_total_mass,
            "links": link_report,
        },
    )


def compute_urdf_fk_leg(
    joints_by_name: Dict[str, ET.Element],
    leg: str,
    q: Tuple[float, float, float],
) -> Dict[str, np.ndarray]:
    """Compute transforms along base_link -> hip -> thigh -> shin -> foot purely from URDF XML."""
    chain = [
        (f"{leg}_haa_joint", q[0]),
        (f"{leg}_hfe_joint", q[1]),
        (f"{leg}_kfe_joint", q[2]),
        (f"{leg}_foot_joint", 0.0),
    ]
    T_world = np.eye(4, dtype=np.float64)
    frames: Dict[str, np.ndarray] = {"base_link": T_world.copy()}
    T_hip_local = np.eye(4, dtype=np.float64)
    in_hip = False

    for jname, angle in chain:
        je = joints_by_name[jname]
        xyz, rpy = parse_origin(je.find("origin"))
        T_orig = make_se3(rpy_to_matrix(rpy), xyz)
        jtype = je.attrib.get("type", "fixed")
        if jtype == "revolute":
            axis = parse_vec3(je.find("axis").attrib["xyz"])  # type: ignore[union-attr]
            T_motion = make_se3(axis_angle_to_matrix(axis, angle), np.zeros(3))
        else:
            T_motion = np.eye(4, dtype=np.float64)

        T_step = T_orig @ T_motion
        T_world = T_world @ T_step
        child_name = je.find("child").attrib["link"]  # type: ignore[union-attr]
        frames[child_name] = T_world.copy()

        if in_hip:
            T_hip_local = T_hip_local @ T_step
            frames[f"{child_name}_in_hip"] = T_hip_local.copy()
        if child_name == f"{leg}_hip_link":
            in_hip = True

    return frames


def check_forward_kinematics(root: ET.Element) -> CheckResult:
    joints = {e.attrib.get("name", ""): e for e in root.findall("joint")}
    links = {e.attrib.get("name", ""): e for e in root.findall("link")}
    errors: List[str] = []
    fk_data: Dict[str, Any] = {"zero_pose": {}, "nominal_pose": {}}

    # Verify foot collision sphere radius from URDF directly
    foot_radii: Dict[str, float] = {}
    for leg in LEGS:
        fe = links.get(f"{leg}_foot_link")
        r_found: Optional[float] = None
        if fe is not None:
            for col in fe.findall("collision"):
                sph = col.find("geometry/sphere")
                if sph is not None and "radius" in sph.attrib:
                    r_found = float(sph.attrib["radius"])
                    break
        if r_found is None:
            errors.append(
                f"{leg}_foot_link: missing sphere <collision><geometry><sphere radius='0.014'/>"
            )
            foot_radii[leg] = R_FOOT
        else:
            foot_radii[leg] = r_found
            if abs(r_found - R_FOOT) > 1e-5:
                errors.append(
                    f"{leg}_foot_link: collision sphere radius={r_found} != {R_FOOT}"
                )

    for leg in LEGS:
        xs, ys = LEG_SIGNS[leg]
        r_f = foot_radii[leg]

        # 1) Zero pose q = [0, 0, 0]
        try:
            f0 = compute_urdf_fk_leg(joints, leg, Q_ZERO)
        except Exception as exc:
            errors.append(f"{leg} zero-pose FK error: {exc}")
            continue

        p_foot_0 = f0[f"{leg}_foot_link"][:3, 3]
        z_tan_0 = float(p_foot_0[2]) - r_f
        exp_foot_0 = np.array([xs * L_HALF_X, ys * (W_HALF_Y + L1_HIP), -(L2_THIGH + L3_SHIN)])
        exp_tan_0 = -(L2_THIGH + L3_SHIN + R_FOOT)

        err_0 = float(np.linalg.norm(p_foot_0 - exp_foot_0))
        if not np.allclose(p_foot_0, exp_foot_0, atol=TOL_FK_ZERO):
            errors.append(
                f"{leg} zero-pose foot center={np.round(p_foot_0, 5).tolist()} != "
                f"{np.round(exp_foot_0, 5).tolist()} (norm={err_0:.6f})"
            )
        if abs(z_tan_0 - exp_tan_0) > TOL_FK_ZERO:
            errors.append(
                f"{leg} zero-pose foot tangent z={z_tan_0:.5f} != {exp_tan_0:.5f}"
            )
        fk_data["zero_pose"][leg] = {
            "foot_center_m": [round(float(v), 6) for v in p_foot_0],
            "foot_tangent_z_m": round(z_tan_0, 6),
        }

        # 2) Nominal trailing-knee pose q_nom = [0.0, +0.7503, -1.4470]
        fn = compute_urdf_fk_leg(joints, leg, Q_NOM)
        p_knee_hip = fn[f"{leg}_shin_link_in_hip"][:3, 3]
        p_foot_n = fn[f"{leg}_foot_link"][:3, 3]
        z_tan_n = float(p_foot_n[2]) - r_f

        exp_foot_n = np.array([xs * L_HALF_X, ys * (W_HALF_Y + L1_HIP), -0.2010])
        exp_tan_n = -0.2150

        if not (p_knee_hip[0] < 0.0):
            errors.append(
                f"{leg} nominal knee x_hip={p_knee_hip[0]:.5f} >= 0 (NOT trailing-knee '<<'!)"
            )
        if abs(float(p_knee_hip[0]) - (-0.0886)) > TOL_FK_NOM:
            errors.append(
                f"{leg} nominal knee x_hip={p_knee_hip[0]:.5f} != -0.0886 (tol={TOL_FK_NOM})"
            )
        if not np.allclose(p_foot_n, exp_foot_n, atol=TOL_FK_NOM):
            errors.append(
                f"{leg} nominal foot center={np.round(p_foot_n, 5).tolist()} != "
                f"{np.round(exp_foot_n, 5).tolist()}"
            )
        if abs(z_tan_n - exp_tan_n) > TOL_FK_NOM:
            errors.append(
                f"{leg} nominal foot tangent z={z_tan_n:.5f} != {exp_tan_n:.5f}"
            )

        fk_data["nominal_pose"][leg] = {
            "knee_in_hip_m": [round(float(v), 6) for v in p_knee_hip],
            "foot_center_m": [round(float(v), 6) for v in p_foot_n],
            "foot_tangent_z_m": round(z_tan_n, 6),
        }

    if errors:
        return CheckResult(
            "forward_kinematics",
            "FAIL",
            f"{len(errors)} FK error(s): " + "; ".join(errors[:6]),
            {"errors": errors, **fk_data},
        )
    return CheckResult(
        "forward_kinematics",
        "PASS",
        "Zero pose (z_tan=-0.2821 m) & nominal trailing-knee pose "
        "(x_knee=-0.0886 m < 0, z_tan=-0.2150 m) verified for all 4 legs",
        fk_data,
    )


def check_visual_meshes_and_symmetry(
    root: ET.Element, workspace: Path
) -> CheckResult:
    links = {e.attrib.get("name", ""): e for e in root.findall("link")}
    errors: List[str] = []
    stl_cache: Dict[Path, Tuple[Optional[np.ndarray], int, str]] = {}
    link_aabbs: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
    checked_meshes: List[Dict[str, Any]] = []

    for lname in EXPECTED_18_LINKS:
        le = links.get(lname)
        if le is None:
            continue
        link_verts: List[np.ndarray] = []

        for vis in le.findall("visual"):
            mesh_el = vis.find("geometry/mesh")
            if mesh_el is None:
                continue
            uri = mesh_el.attrib.get("filename", "")
            if not uri.startswith("package://quadruped_description/"):
                errors.append(
                    f"{lname}: visual mesh URI '{uri}' does not use 'package://quadruped_description/...'"
                )
                continue

            resolved, via = resolve_package_uri(uri, workspace)
            if resolved is None:
                errors.append(f"{lname}: mesh '{uri}' failed to resolve: {via}")
                continue

            if resolved not in stl_cache:
                stl_cache[resolved] = read_binary_stl_vertices(resolved)
            verts, n_tri, status = stl_cache[resolved]
            if verts is None:
                errors.append(f"{lname}: mesh '{resolved.name}' invalid binary STL: {status}")
                continue

            scale = parse_vec3(mesh_el.attrib.get("scale"), default=(1.0, 1.0, 1.0))
            xyz, rpy = parse_origin(vis.find("origin"))
            R = rpy_to_matrix(rpy)
            v_link = (verts * scale[None, :]) @ R.T + xyz[None, :]
            link_verts.append(v_link)

            checked_meshes.append(
                {
                    "link": lname,
                    "uri": uri,
                    "resolved": str(resolved),
                    "via": via,
                    "triangles": n_tri,
                }
            )

        if link_verts:
            all_v = np.concatenate(link_verts, axis=0)
            link_aabbs[lname] = (all_v.min(axis=0), all_v.max(axis=0))

    # Ensure primary structural links actually have visual STL meshes
    required_mesh_links = ["base_link"] + [
        f"{leg}_{part}_link"
        for leg in LEGS
        for part in ("hip", "thigh", "shin")
    ]
    missing_visuals = [ln for ln in required_mesh_links if ln not in link_aabbs]
    if missing_visuals:
        errors.append(f"Links missing visual STL meshes: {missing_visuals}")

    # Left/Right mirror symmetry: FL vs FR, RL vs RR
    symmetry_report: Dict[str, Any] = {}
    for pair_label, left_leg, right_leg in (("front", "fl", "fr"), ("rear", "rl", "rr")):
        for part in ("hip", "thigh", "shin", "foot"):
            ln_l = f"{left_leg}_{part}_link"
            ln_r = f"{right_leg}_{part}_link"
            if ln_l not in link_aabbs and ln_r not in link_aabbs:
                continue  # e.g. analytic sphere visual on foot_link
            if (ln_l in link_aabbs) != (ln_r in link_aabbs):
                errors.append(
                    f"Asymmetric visual mesh presence: {ln_l} vs {ln_r}"
                )
                continue

            min_l, max_l = link_aabbs[ln_l]
            min_r, max_r = link_aabbs[ln_r]

            dx_min = abs(float(min_l[0] - min_r[0]))
            dx_max = abs(float(max_l[0] - max_r[0]))
            dz_min = abs(float(min_l[2] - min_r[2]))
            dz_max = abs(float(max_l[2] - max_r[2]))
            # Y mirror: [ymin_R, ymax_R] == [-ymax_L, -ymin_L]
            dy_mirror_1 = abs(float(min_r[1] + max_l[1]))
            dy_mirror_2 = abs(float(max_r[1] + min_l[1]))

            max_err = max(dx_min, dx_max, dz_min, dz_max, dy_mirror_1, dy_mirror_2)
            key = f"{pair_label}_{part}"
            symmetry_report[key] = {
                "left_bbox_min_m": [round(float(x), 5) for x in min_l],
                "left_bbox_max_m": [round(float(x), 5) for x in max_l],
                "right_bbox_min_m": [round(float(x), 5) for x in min_r],
                "right_bbox_max_m": [round(float(x), 5) for x in max_r],
                "max_asymmetry_mm": round(max_err * 1000.0, 4),
            }
            if max_err > TOL_MESH_SYM:
                errors.append(
                    f"Mirror symmetry failed for {ln_l} vs {ln_r}: "
                    f"dX=({dx_min*1e3:.2f},{dx_max*1e3:.2f})mm, "
                    f"dY_mirror=({dy_mirror_1*1e3:.2f},{dy_mirror_2*1e3:.2f})mm, "
                    f"dZ=({dz_min*1e3:.2f},{dz_max*1e3:.2f})mm > 0.50 mm"
                )

    if errors:
        return CheckResult(
            "visual_meshes_and_symmetry",
            "FAIL",
            f"{len(errors)} mesh/symmetry error(s): " + "; ".join(errors[:6]),
            {
                "mesh_count": len(checked_meshes),
                "symmetry": symmetry_report,
                "errors": errors,
            },
        )
    max_sym_mm = (
        max(v["max_asymmetry_mm"] for v in symmetry_report.values())
        if symmetry_report
        else 0.0
    )
    return CheckResult(
        "visual_meshes_and_symmetry",
        "PASS",
        f"{len(checked_meshes)} binary STL visual mesh refs verified across "
        f"{len(stl_cache)} unique files; FL/FR & RL/RR mirror symmetry max err={max_sym_mm:.3f} mm <= 0.50 mm",
        {
            "mesh_ref_count": len(checked_meshes),
            "unique_stl_count": len(stl_cache),
            "max_asymmetry_mm": max_sym_mm,
            "symmetry": symmetry_report,
        },
    )


def check_ros2_control(root: ET.Element, use_sim: bool) -> CheckResult:
    rc_blocks = root.findall("ros2_control")
    if not rc_blocks:
        return CheckResult("ros2_control", "FAIL", "Missing <ros2_control> element")

    errors: List[str] = []
    expected_plugin_token = "GazeboSimSystem" if use_sim else "DingoXHardwareInterface"

    all_joint_names: List[str] = []
    found_plugins: List[str] = []

    for rc in rc_blocks:
        hw_plugin = rc.find("hardware/plugin")
        plugin_text = (hw_plugin.text or "").strip() if hw_plugin is not None else ""
        found_plugins.append(plugin_text)

        for je in rc.findall("joint"):
            jname = je.attrib.get("name", "")
            all_joint_names.append(jname)

            cmd_ifaces = {
                ci.attrib.get("name", "") for ci in je.findall("command_interface")
            }
            state_ifaces = {
                si.attrib.get("name", "") for si in je.findall("state_interface")
            }
            if "position" not in cmd_ifaces:
                errors.append(
                    f"{jname}: missing 'position' command_interface (got {sorted(cmd_ifaces)})"
                )
            for req_s in ("position", "velocity", "effort"):
                if req_s not in state_ifaces:
                    errors.append(
                        f"{jname}: missing '{req_s}' state_interface (got {sorted(state_ifaces)})"
                    )

    if not any(expected_plugin_token in p for p in found_plugins):
        errors.append(
            f"Expected hardware plugin containing '{expected_plugin_token}' "
            f"(use_sim={use_sim}), got {found_plugins}"
        )

    if all_joint_names != CANONICAL_12_JOINTS:
        errors.append(
            f"<ros2_control> joint order mismatch: got {all_joint_names} != {CANONICAL_12_JOINTS}"
        )

    if errors:
        return CheckResult(
            "ros2_control",
            "FAIL",
            f"{len(errors)} error(s): " + "; ".join(errors[:6]),
            {"plugins": found_plugins, "joints": all_joint_names, "errors": errors},
        )
    return CheckResult(
        "ros2_control",
        "PASS",
        f"Plugin={found_plugins[0]}; 12 joints in exact canonical order with "
        f"position cmd & position/velocity/effort state interfaces",
        {"plugins": found_plugins, "joints": all_joint_names},
    )


def check_gazebo_sdf(urdf_xml: str) -> CheckResult:
    sdf_cmd = find_sdf_cli()
    if sdf_cmd is None:
        return CheckResult(
            "gazebo_fortress_sdf",
            "FAIL",
            "Neither 'ign sdf -p' nor 'gz sdf -p' found on PATH",
        )

    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=True) as tmp:
        tmp.write(urdf_xml)
        tmp.flush()
        proc = subprocess.run(
            sdf_cmd + [tmp.name], capture_output=True, text=True, timeout=30
        )

    if proc.returncode != 0 or not proc.stdout.strip():
        return CheckResult(
            "gazebo_fortress_sdf",
            "FAIL",
            f"{' '.join(sdf_cmd)} failed (rc={proc.returncode}): "
            f"{(proc.stderr or proc.stdout).strip()[:400]}",
        )

    sdf_text = proc.stdout.strip()
    try:
        sdf_root = ET.fromstring(sdf_text)
    except ET.ParseError as exc:
        return CheckResult(
            "gazebo_fortress_sdf",
            "FAIL",
            f"Failed to parse converted SDF XML: {exc}",
        )

    model = sdf_root.find("model")
    if model is None:
        return CheckResult(
            "gazebo_fortress_sdf", "FAIL", "Converted SDF has no <model> element"
        )

    errors: List[str] = []
    sdf_links: Dict[str, ET.Element] = {
        e.attrib.get("name", ""): e for e in model.findall("link")
    }

    # 1) Fixed-joint link survival (imu_link + 4 foot_links, plus all 18 links)
    critical_fixed_links = ["imu_link"] + [f"{leg}_foot_link" for leg in LEGS]
    missing_critical = [ln for ln in critical_fixed_links if ln not in sdf_links]
    if missing_critical:
        errors.append(
            f"Fixed-joint links LUMPED/MISSING in SDF (check <preserveFixedJoint>true</preserveFixedJoint>): "
            f"{missing_critical}"
        )
    missing_any = [ln for ln in EXPECTED_18_LINKS if ln not in sdf_links]
    if missing_any:
        errors.append(f"Links missing from converted SDF: {missing_any}")

    # 2) All 4 foot contact sensors reference an existing collision inside the converted SDF
    contact_details: Dict[str, Any] = {}
    all_sdf_collisions: Dict[str, str] = {}
    for ln, le in sdf_links.items():
        for col in le.findall("collision"):
            cname = col.attrib.get("name", "")
            if cname:
                all_sdf_collisions[cname] = ln

    for leg in LEGS:
        foot_ln = f"{leg}_foot_link"
        sensor_name = f"{leg}_contact_sensor"
        foot_el = sdf_links.get(foot_ln)

        if foot_el is None:
            errors.append(f"{sensor_name}: parent link '{foot_ln}' absent in SDF")
            continue

        foot_colls = [
            c.attrib.get("name", "")
            for c in foot_el.findall("collision")
            if c.attrib.get("name")
        ]
        # Find contact sensor on foot_link (or report if misplaced elsewhere)
        sensor_el = None
        for s in foot_el.findall("sensor"):
            if s.attrib.get("name") == sensor_name:
                sensor_el = s
                break

        if sensor_el is None:
            errors.append(
                f"{sensor_name}: not found inside SDF link '{foot_ln}'"
            )
            continue

        if sensor_el.attrib.get("type") != "contact":
            errors.append(
                f"{sensor_name}: type='{sensor_el.attrib.get('type')}' != 'contact'"
            )

        coll_ref_el = sensor_el.find("contact/collision")
        coll_ref = (
            (coll_ref_el.text or "").strip() if coll_ref_el is not None else ""
        )
        if not coll_ref:
            errors.append(f"{sensor_name}: missing <contact><collision> target")
        elif coll_ref not in foot_colls:
            errors.append(
                f"{sensor_name}: <contact><collision>='{coll_ref}' does NOT match "
                f"any SDF collision in '{foot_ln}' (actual SDF collisions: {foot_colls})"
            )

        contact_details[leg] = {
            "sensor": sensor_name,
            "referenced_collision": coll_ref,
            "link_sdf_collisions": foot_colls,
            "matched": bool(coll_ref and coll_ref in foot_colls),
        }

    # 3) IMU sensor: imu_sensor at 200 Hz on /imu/data_raw
    imu_el = sdf_links.get("imu_link")
    imu_detail: Dict[str, Any] = {}
    if imu_el is None:
        errors.append("imu_sensor: 'imu_link' missing in SDF")
    else:
        imu_sensor = None
        for s in imu_el.findall("sensor"):
            if s.attrib.get("name") == "imu_sensor":
                imu_sensor = s
                break
        if imu_sensor is None:
            errors.append("imu_sensor: not found inside SDF link 'imu_link'")
        else:
            s_type = imu_sensor.attrib.get("type", "")
            rate_el = imu_sensor.find("update_rate")
            topic_el = imu_sensor.find("topic")
            rate_val = (
                float(rate_el.text.strip())
                if (rate_el is not None and rate_el.text)
                else None
            )
            topic_val = (
                topic_el.text.strip()
                if (topic_el is not None and topic_el.text)
                else ""
            )
            imu_detail = {
                "type": s_type,
                "update_rate_hz": rate_val,
                "topic": topic_val,
            }
            if s_type != "imu":
                errors.append(f"imu_sensor: type='{s_type}' != 'imu'")
            if rate_val is None or abs(rate_val - 200.0) > 1e-3:
                errors.append(f"imu_sensor: update_rate={rate_val} != 200.0 Hz")
            if topic_val != "/imu/data_raw":
                errors.append(
                    f"imu_sensor: topic='{topic_val}' != '/imu/data_raw'"
                )

    # 4) GazeboSimROS2ControlPlugin present in SDF
    plugins = model.findall("plugin") + sdf_root.findall("plugin")
    plugin_names = [p.attrib.get("name", "") for p in plugins]
    plugin_files = [p.attrib.get("filename", "") for p in plugins]
    has_gz_ros2_ctrl = any(
        "GazeboSimROS2ControlPlugin" in name for name in plugin_names
    )
    if not has_gz_ros2_ctrl:
        errors.append(
            f"GazeboSimROS2ControlPlugin not found in converted SDF plugins (found: {plugin_names})"
        )

    if errors:
        return CheckResult(
            "gazebo_fortress_sdf",
            "FAIL",
            f"{len(errors)} SDF error(s): " + "; ".join(errors[:5]),
            {
                "sdf_cli": " ".join(sdf_cmd),
                "sdf_link_count": len(sdf_links),
                "contacts": contact_details,
                "imu": imu_detail,
                "plugins": list(zip(plugin_names, plugin_files)),
                "errors": errors,
            },
        )
    return CheckResult(
        "gazebo_fortress_sdf",
        "PASS",
        f"SDF ({len(sdf_links)} links): imu_link & 4 foot_links preserved; "
        f"4 contact sensors bound to live SDF collisions; imu_sensor 200 Hz @ /imu/data_raw; "
        f"GazeboSimROS2ControlPlugin present",
        {
            "sdf_cli": " ".join(sdf_cmd),
            "sdf_link_count": len(sdf_links),
            "contacts": contact_details,
            "imu": imu_detail,
            "plugins": list(zip(plugin_names, plugin_files)),
        },
    )


# =============================================================================
# Runner & Reporting
# =============================================================================


def validate_configuration(
    config_name: str,
    enable_payload: bool,
    use_sim: bool,
    xacro_path: Path,
    workspace: Path,
    spec: Dict[str, Any],
) -> Dict[str, Any]:
    checks: List[CheckResult] = []

    urdf_xml, root, c_xacro = expand_xacro(xacro_path, enable_payload, use_sim)
    checks.append(c_xacro)

    if urdf_xml is not None and root is not None:
        checks.append(run_check_urdf(urdf_xml))
        checks.append(check_links_and_joints_topology(root))
        checks.append(check_joint_parameters(root))
        checks.append(check_inertials_and_masses(root, enable_payload, spec))
        checks.append(check_forward_kinematics(root))
        checks.append(check_visual_meshes_and_symmetry(root, workspace))
        checks.append(check_ros2_control(root, use_sim))
        if use_sim:
            checks.append(check_gazebo_sdf(urdf_xml))
        else:
            checks.append(
                CheckResult(
                    "gazebo_fortress_sdf",
                    "SKIP",
                    "Skipped for use_sim=false (hardware configuration)",
                )
            )

    passed = all(c.status != "FAIL" for c in checks)
    return {
        "config_name": config_name,
        "enable_payload": enable_payload,
        "use_sim": use_sim,
        "passed": passed,
        "checks": [c.to_dict() for c in checks],
    }


def print_summary_table(results: List[Dict[str, Any]]) -> None:
    col_cfg = 14
    col_chk = 28
    col_st = 6
    width = col_cfg + col_chk + col_st + 66

    print("=" * width)
    print(" DINGO-X PHASE 4 URDF & GAZEBO FORTRESS SDF VALIDATION REPORT")
    print("=" * width)
    header = (
        f"{'CONFIG':<{col_cfg}} | {'CHECK':<{col_chk}} | {'STATUS':<{col_st}} | DETAIL"
    )
    print(header)
    print("-" * width)

    for cfg in results:
        cfg_label = cfg["config_name"]
        for idx, chk in enumerate(cfg["checks"]):
            left = cfg_label if idx == 0 else ""
            detail = chk["detail"]
            if len(detail) > 96:
                detail = detail[:93] + "..."
            print(
                f"{left:<{col_cfg}} | {chk['name']:<{col_chk}} | "
                f"{chk['status']:<{col_st}} | {detail}"
            )
        print("-" * width)

    total = sum(len(c["checks"]) for c in results)
    n_pass = sum(
        1 for c in results for chk in c["checks"] if chk["status"] == "PASS"
    )
    n_fail = sum(
        1 for c in results for chk in c["checks"] if chk["status"] == "FAIL"
    )
    n_skip = sum(
        1 for c in results for chk in c["checks"] if chk["status"] == "SKIP"
    )
    overall = "PASS" if n_fail == 0 else "FAIL"
    print(
        f" OVERALL VERDICT: {overall}  "
        f"(PASS={n_pass}, FAIL={n_fail}, SKIP={n_skip}, TOTAL={total})"
    )
    print("=" * width)


def parse_args() -> argparse.Namespace:
    default_ws = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(
        description="Validate Dingo-X Phase 4 URDF/Xacro and Gazebo Fortress SDF."
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=default_ws,
        help=f"Workspace root (default: {default_ws})",
    )
    parser.add_argument(
        "--xacro",
        type=Path,
        default=None,
        help="Path to dingo_x.urdf.xacro (default: <ws>/src/quadruped_description/urdf/dingo_x.urdf.xacro)",
    )
    parser.add_argument(
        "--report",
        type=Path,
        default=None,
        help="JSON output path (default: <ws>/docs/validation/phase4_urdf_report.json)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    workspace = args.workspace.resolve()
    xacro_path = (
        args.xacro.resolve()
        if args.xacro is not None
        else workspace / "src" / "quadruped_description" / "urdf" / "dingo_x.urdf.xacro"
    )
    spec_path = workspace / "cad" / "specs" / "dingo_x_cad_params.yaml"
    report_path = (
        args.report.resolve()
        if args.report is not None
        else workspace / "docs" / "validation" / "phase4_urdf_report.json"
    )

    if not spec_path.exists():
        print(f"ERROR: Spec YAML not found: {spec_path}", file=sys.stderr)
        return 2

    spec = load_spec_yaml(spec_path)
    config_results: List[Dict[str, Any]] = []
    for cfg_name, enable_payload, use_sim in CONFIG_MATRIX:
        res = validate_configuration(
            cfg_name, enable_payload, use_sim, xacro_path, workspace, spec
        )
        config_results.append(res)

    print_summary_table(config_results)

    n_pass = sum(
        1 for c in config_results for chk in c["checks"] if chk["status"] == "PASS"
    )
    n_fail = sum(
        1 for c in config_results for chk in c["checks"] if chk["status"] == "FAIL"
    )
    n_skip = sum(
        1 for c in config_results for chk in c["checks"] if chk["status"] == "SKIP"
    )
    overall_pass = n_fail == 0

    report = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "workspace": str(workspace),
        "xacro_path": str(xacro_path),
        "spec_path": str(spec_path),
        "overall_pass": overall_pass,
        "counts": {
            "pass": n_pass,
            "fail": n_fail,
            "skip": n_skip,
            "total": n_pass + n_fail + n_skip,
        },
        "configurations": config_results,
    }

    report_path.parent.mkdir(parents=True, exist_ok=True)
    with report_path.open("w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)
    print(f"JSON report written to: {report_path}")

    return 0 if overall_pass else 1


if __name__ == "__main__":
    sys.exit(main())
