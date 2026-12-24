"""Quantitative benchmarking KPI engine and regression suite for Dingo-X."""

from .metrics import (
    compute_attitude_metrics,
    compute_effort_proxy,
    compute_foot_placement_metrics,
    compute_joint_tracking_metrics,
    compute_locomotion_metrics,
    compute_reduction_pct,
    compute_settling_time,
)

__all__ = [
    "compute_attitude_metrics",
    "compute_settling_time",
    "compute_joint_tracking_metrics",
    "compute_foot_placement_metrics",
    "compute_locomotion_metrics",
    "compute_effort_proxy",
    "compute_reduction_pct",
]
