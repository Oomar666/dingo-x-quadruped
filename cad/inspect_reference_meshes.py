#!/usr/bin/env python3
"""Inspect reference DingoQuadruped STL (and DAE) meshes for geometry, scale, and frames.

Parses every STL mesh (binary or ASCII) in cad/reference_dingo/meshes/ using pure
Python, computes file size, SHA-256, triangle count, raw bounding box, detected unit
scale (meters vs. millimeters), and bounding box normalized to meters. Also audits
COLLADA (.dae) metadata (<unit>, <up_axis>) so Phase 4 Xacro authoring has exact
scale and frame references.

Outputs a formatted table to stdout and writes a JSON report to:
  cad/reference_dingo/mesh_audit.json
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


SCRIPT_DIR = Path(__file__).resolve().parent
REF_DIR = SCRIPT_DIR / "reference_dingo"
MESH_DIR = REF_DIR / "meshes"
REPORT_PATH = REF_DIR / "mesh_audit.json"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_stl(path: Path) -> dict[str, Any]:
    """Parse binary or ASCII STL without external dependencies."""
    data = path.read_bytes()
    size = len(data)
    if size < 15:
        raise ValueError(f"STL file too small ({size} bytes): {path}")

    min_x = min_y = min_z = math.inf
    max_x = max_y = max_z = -math.inf

    is_binary = False
    tri_count = 0
    if size >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if 84 + tri_count * 50 == size:
            is_binary = True

    if is_binary:
        fmt = "binary_stl"
        # Each triangle record is 50 bytes: 3f normal + 3*(3f vertex) + H attr
        for rec in struct.iter_unpack("<12fH", data[84:]):
            # Vertices at indices (3,4,5), (6,7,8), (9,10,11)
            for idx in (3, 6, 9):
                x, y, z = rec[idx], rec[idx + 1], rec[idx + 2]
                if x < min_x:
                    min_x = x
                if x > max_x:
                    max_x = x
                if y < min_y:
                    min_y = y
                if y > max_y:
                    max_y = y
                if z < min_z:
                    min_z = z
                if z > max_z:
                    max_z = z
    else:
        fmt = "ascii_stl"
        vert_count = 0
        text = data.decode("utf-8", errors="replace")
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.startswith("vertex "):
                parts = stripped.split()
                if len(parts) >= 4:
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    vert_count += 1
                    if x < min_x:
                        min_x = x
                    if x > max_x:
                        max_x = x
                    if y < min_y:
                        min_y = y
                    if y > max_y:
                        max_y = y
                    if z < min_z:
                        min_z = z
                    if z > max_z:
                        max_z = z
        tri_count = vert_count // 3
        if tri_count == 0:
            raise ValueError(f"No vertices parsed in ASCII STL: {path}")

    raw_extent = [max_x - min_x, max_y - min_y, max_z - min_z]
    max_dim = max(raw_extent)

    # Heuristic for a small (~0.4 m) quadruped:
    # Links/body in meters have max dimension in [0.01, 1.0]; in mm they are [10, 1000].
    if max_dim > 2.0:
        detected_unit = "millimeters"
        scale_to_meters = 0.001
    else:
        detected_unit = "meters"
        scale_to_meters = 1.0

    min_m = [round(v * scale_to_meters, 6) for v in (min_x, min_y, min_z)]
    max_m = [round(v * scale_to_meters, 6) for v in (max_x, max_y, max_z)]
    ext_m = [round(v * scale_to_meters, 6) for v in raw_extent]
    ctr_m = [round(0.5 * (a + b), 6) for a, b in zip(min_m, max_m)]

    return {
        "filename": path.name,
        "format": fmt,
        "file_size_bytes": size,
        "sha256": sha256_file(path),
        "triangle_count": tri_count,
        "detected_unit": detected_unit,
        "scale_to_meters": scale_to_meters,
        "raw_bbox": {
            "min": [round(min_x, 6), round(min_y, 6), round(min_z, 6)],
            "max": [round(max_x, 6), round(max_y, 6), round(max_z, 6)],
            "extent": [round(v, 6) for v in raw_extent],
        },
        "bbox_meters": {
            "min_x": min_m[0],
            "max_x": max_m[0],
            "min_y": min_m[1],
            "max_y": max_m[1],
            "min_z": min_m[2],
            "max_z": max_m[2],
            "extent_xyz": ext_m,
            "centroid_xyz": ctr_m,
        },
    }


def parse_dae_metadata(path: Path) -> dict[str, Any]:
    """Inspect COLLADA (.dae) asset unit, up_axis, and position array bounds."""
    size = path.stat().st_size
    tree = ET.parse(path)
    root = tree.getroot()

    # Handle COLLADA XML namespace transparently
    ns = ""
    if root.tag.startswith("{"):
        ns = root.tag.split("}")[0] + "}"

    unit_name = "unknown"
    unit_meter = None
    up_axis = "unknown"
    asset = root.find(f"{ns}asset")
    if asset is not None:
        unit_el = asset.find(f"{ns}unit")
        if unit_el is not None:
            unit_name = unit_el.attrib.get("name", "unknown")
            meter_str = unit_el.attrib.get("meter")
            if meter_str is not None:
                unit_meter = float(meter_str)
        up_el = asset.find(f"{ns}up_axis")
        if up_el is not None and up_el.text:
            up_axis = up_el.text.strip()

    # Compute raw vertex bounds across all mesh position float_arrays
    min_x = min_y = min_z = math.inf
    max_x = max_y = max_z = -math.inf
    pos_count = 0
    for source in root.findall(f".//{ns}geometry/{ns}mesh/{ns}source"):
        sid = source.attrib.get("id", "").lower()
        if "position" not in sid:
            continue
        fa = source.find(f"{ns}float_array")
        if fa is None or not fa.text:
            continue
        vals = [float(tok) for tok in fa.text.split()]
        for i in range(0, len(vals) - 2, 3):
            x, y, z = vals[i], vals[i + 1], vals[i + 2]
            pos_count += 1
            if x < min_x:
                min_x = x
            if x > max_x:
                max_x = x
            if y < min_y:
                min_y = y
            if y > max_y:
                max_y = y
            if z < min_z:
                min_z = z
            if z > max_z:
                max_z = z

    scale = unit_meter if unit_meter is not None else 1.0
    bbox_m = None
    raw_ext = None
    if pos_count > 0:
        raw_ext = [round(max_x - min_x, 6), round(max_y - min_y, 6), round(max_z - min_z, 6)]
        bbox_m = {
            "min_x": round(min_x * scale, 6),
            "max_x": round(max_x * scale, 6),
            "min_y": round(min_y * scale, 6),
            "max_y": round(max_y * scale, 6),
            "min_z": round(min_z * scale, 6),
            "max_z": round(max_z * scale, 6),
            "extent_xyz": [round(v * scale, 6) for v in raw_ext],
        }

    return {
        "filename": path.name,
        "format": "collada_dae",
        "file_size_bytes": size,
        "sha256": sha256_file(path),
        "declared_unit_name": unit_name,
        "declared_unit_meter": unit_meter,
        "up_axis": up_axis,
        "vertex_count": pos_count,
        "raw_extent_xyz": raw_ext,
        "bbox_meters": bbox_m,
    }


def main() -> int:
    if not MESH_DIR.is_dir():
        print(f"ERROR: Mesh directory not found: {MESH_DIR}", file=sys.stderr)
        return 1

    stl_paths = sorted(p for p in MESH_DIR.iterdir() if p.is_file() and p.suffix.lower() == ".stl")
    dae_paths = sorted(p for p in MESH_DIR.iterdir() if p.is_file() and p.suffix.lower() == ".dae")

    if not stl_paths:
        print(f"ERROR: No STL files found in {MESH_DIR}", file=sys.stderr)
        return 1

    stl_results = [parse_stl(p) for p in stl_paths]
    dae_results = [parse_dae_metadata(p) for p in dae_paths]

    units_summary: dict[str, int] = {}
    for r in stl_results:
        u = r["detected_unit"]
        units_summary[u] = units_summary.get(u, 0) + 1

    report = {
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "mesh_directory": str(MESH_DIR),
        "summary": {
            "stl_count": len(stl_results),
            "dae_count": len(dae_results),
            "total_stl_bytes": sum(r["file_size_bytes"] for r in stl_results),
            "total_dae_bytes": sum(r["file_size_bytes"] for r in dae_results),
            "total_stl_triangles": sum(r["triangle_count"] for r in stl_results),
            "stl_detected_units": units_summary,
        },
        "stl_meshes": stl_results,
        "dae_meshes": dae_results,
    }

    REPORT_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    # Pretty console output
    print(f"=== Reference Dingo STL Mesh Audit ({len(stl_results)} STL, {len(dae_results)} DAE) ===")
    header = (
        f"{'Filename':<24} {'Bytes':>9} {'Tris':>7} {'Unit':<11} "
        f"{'BBox X [m]':<21} {'BBox Y [m]':<21} {'BBox Z [m]':<21} {'Extent [m] (dx, dy, dz)'}"
    )
    print(header)
    print("-" * len(header))
    for r in stl_results:
        b = r["bbox_meters"]
        bx = f"[{b['min_x']:+.4f}, {b['max_x']:+.4f}]"
        by = f"[{b['min_y']:+.4f}, {b['max_y']:+.4f}]"
        bz = f"[{b['min_z']:+.4f}, {b['max_z']:+.4f}]"
        ex = f"({b['extent_xyz'][0]:.4f}, {b['extent_xyz'][1]:.4f}, {b['extent_xyz'][2]:.4f})"
        print(
            f"{r['filename']:<24} {r['file_size_bytes']:>9d} {r['triangle_count']:>7d} "
            f"{r['detected_unit']:<11} {bx:<21} {by:<21} {bz:<21} {ex}"
        )

    if dae_results:
        print("\n=== Reference Dingo DAE Mesh Metadata ===")
        dheader = (
            f"{'Filename':<20} {'Bytes':>9} {'Unit':<12} {'Meter':>7} {'UpAxis':<7} "
            f"{'Extent [m] (dx, dy, dz)'}"
        )
        print(dheader)
        print("-" * len(dheader))
        for d in dae_results:
            ex = (
                f"({d['bbox_meters']['extent_xyz'][0]:.4f}, "
                f"{d['bbox_meters']['extent_xyz'][1]:.4f}, "
                f"{d['bbox_meters']['extent_xyz'][2]:.4f})"
                if d["bbox_meters"]
                else "n/a"
            )
            ms = f"{d['declared_unit_meter']:.4f}" if d["declared_unit_meter"] is not None else "n/a"
            print(
                f"{d['filename']:<20} {d['file_size_bytes']:>9d} {d['declared_unit_name']:<12} "
                f"{ms:>7} {d['up_axis']:<7} {ex}"
            )

    print(f"\nSaved JSON report -> {REPORT_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
