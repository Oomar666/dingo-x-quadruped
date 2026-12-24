"""2D support polygon and gravity-projected CoM stability margin for Dingo-X.

Pure NumPy/math implementation (zero ROS dependency) using REP-103 conventions
(+X forward, +Y left, +Z up).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class SupportPolygonResult:
    """Result of support polygon hull construction and signed stability margin."""

    hull_xy: np.ndarray
    com_proj_xy: Tuple[float, float]
    z_plane: float
    stability_margin_m: float
    stance_count: int
    is_statically_stable: bool


def _cross_2d(o: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    return float((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))


def _convex_hull_ccw(points_xy: np.ndarray) -> np.ndarray:
    """Compute the 2D counter-clockwise convex hull using Andrew's monotone chain."""
    n = points_xy.shape[0]
    if n <= 1:
        return points_xy.copy()

    # Lexicographical sort by (x, y) and deduplicate nearly identical points.
    order = np.lexsort((points_xy[:, 1], points_xy[:, 0]))
    sorted_pts = points_xy[order]

    unique_pts = [sorted_pts[0]]
    for pt in sorted_pts[1:]:
        if math.hypot(float(pt[0] - unique_pts[-1][0]), float(pt[1] - unique_pts[-1][1])) > 1e-9:
            unique_pts.append(pt)

    if len(unique_pts) <= 2:
        return np.asarray(unique_pts, dtype=np.float64)

    lower: list[np.ndarray] = []
    for pt in unique_pts:
        while len(lower) >= 2 and _cross_2d(lower[-2], lower[-1], pt) <= 1e-12:
            lower.pop()
        lower.append(pt)

    upper: list[np.ndarray] = []
    for pt in reversed(unique_pts):
        while len(upper) >= 2 and _cross_2d(upper[-2], upper[-1], pt) <= 1e-12:
            upper.pop()
        upper.append(pt)

    hull = lower[:-1] + upper[:-1]
    return np.asarray(hull, dtype=np.float64)


def _point_to_segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    """Euclidean distance from 2D point ``p`` to line segment ``[a, b]``."""
    ab = b - a
    denom = float(ab[0] * ab[0] + ab[1] * ab[1])
    if denom <= 1e-15:
        return math.hypot(float(p[0] - a[0]), float(p[1] - a[1]))
    t = float(((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / denom)
    t = max(0.0, min(1.0, t))
    proj_x = float(a[0]) + t * float(ab[0])
    proj_y = float(a[1]) + t * float(ab[1])
    return math.hypot(float(p[0]) - proj_x, float(p[1]) - proj_y)


def compute_support_polygon(
    foot_positions_body: Sequence[Sequence[float]],
    in_stance: Sequence[bool],
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    com_body: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> SupportPolygonResult:
    """Compute the 2D support polygon and signed CoM stability margin in ``base_link``.

    World gravity ``[0, 0, -1]`` transformed into ``base_link`` via
    ``R(roll, pitch)^T @ [0, 0, -1]`` is::

        g_unit_body = [+sin(pitch), -sin(roll) * cos(pitch), -cos(roll) * cos(pitch)]

    The body CoM is projected along ``g_unit_body`` onto the mean stance-foot
    plane ``z = z_plane``.
    """
    stance_pts = [
        (float(pos[0]), float(pos[1]), float(pos[2]))
        for pos, active in zip(foot_positions_body, in_stance)
        if active
    ]
    stance_count = len(stance_pts)

    cx, cy, cz = float(com_body[0]), float(com_body[1]), float(com_body[2])

    if stance_count == 0:
        return SupportPolygonResult(
            hull_xy=np.empty((0, 2), dtype=np.float64),
            com_proj_xy=(cx, cy),
            z_plane=0.0,
            stability_margin_m=-1.0,
            stance_count=0,
            is_statically_stable=False,
        )

    stance_arr = np.asarray(stance_pts, dtype=np.float64)
    z_plane = float(np.mean(stance_arr[:, 2]))

    # Project body CoM along world gravity vector onto z = z_plane.
    sr = math.sin(roll_rad)
    cr = math.cos(roll_rad)
    sp = math.sin(pitch_rad)
    cp = math.cos(pitch_rad)

    gx = sp
    gy = -sr * cp
    gz = -cr * cp

    if abs(gz) > 1e-6:
        t = (z_plane - cz) / gz
        com_proj_x = cx + t * gx
        com_proj_y = cy + t * gy
    else:
        com_proj_x = cx
        com_proj_y = cy

    com_proj_xy = (com_proj_x, com_proj_y)
    p = np.array([com_proj_x, com_proj_y], dtype=np.float64)

    pts_xy = stance_arr[:, :2]
    hull_xy = _convex_hull_ccw(pts_xy)
    m = hull_xy.shape[0]

    if m == 1:
        dist = math.hypot(float(p[0] - hull_xy[0, 0]), float(p[1] - hull_xy[0, 1]))
        margin = -dist
        return SupportPolygonResult(
            hull_xy=hull_xy,
            com_proj_xy=com_proj_xy,
            z_plane=z_plane,
            stability_margin_m=margin,
            stance_count=stance_count,
            is_statically_stable=False,
        )

    if m == 2:
        dist = _point_to_segment_distance(p, hull_xy[0], hull_xy[1])
        margin = -dist
        return SupportPolygonResult(
            hull_xy=hull_xy,
            com_proj_xy=com_proj_xy,
            z_plane=z_plane,
            stability_margin_m=margin,
            stance_count=stance_count,
            is_statically_stable=False,
        )

    # Non-collinear convex polygon (m >= 3, CCW vertex order).
    min_signed_edge = math.inf
    min_seg_dist = math.inf
    for i in range(m):
        a = hull_xy[i]
        b = hull_xy[(i + 1) % m]
        ex = float(b[0] - a[0])
        ey = float(b[1] - a[1])
        edge_len = math.hypot(ex, ey)
        if edge_len <= 1e-12:
            continue
        # Inward normal for CCW edge a -> b is (-ey, ex) / edge_len.
        signed_d = (ex * float(p[1] - a[1]) - ey * float(p[0] - a[0])) / edge_len
        if signed_d < min_signed_edge:
            min_signed_edge = signed_d
        seg_d = _point_to_segment_distance(p, a, b)
        if seg_d < min_seg_dist:
            min_seg_dist = seg_d

    if min_signed_edge >= 0.0:
        margin = min_signed_edge
    else:
        margin = -min_seg_dist

    return SupportPolygonResult(
        hull_xy=hull_xy,
        com_proj_xy=com_proj_xy,
        z_plane=z_plane,
        stability_margin_m=margin,
        stance_count=stance_count,
        is_statically_stable=margin > 0.0,
    )
