"""Scores for one run. All use the true state, not the estimate."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from path_tracking_lab.params import param
from path_tracking_lab.simulator import RunResult
from path_tracking_lab.status import Status


@dataclass(frozen=True)
class MetricParams:
    settling_band: float = param(0.1, 0.01, 1.0, "m", "Lateral error that counts as settled")
    curve_threshold: float = param(0.01, 0.001, 0.1, "1/m", "Path curvature above which it counts as a curve")


@dataclass(frozen=True)
class Metrics:
    """nan means "does not apply" or "never happened", not zero."""

    status: str
    rms_lateral: float  # m
    max_lateral: float  # m
    rms_heading_deg: float
    curve_error: float  # m, mean error in curves; positive = inside = cutting the corner
    overshoot: float  # m past the path after an initial offset
    settling_distance: float  # m along the path until the error stays within the settling band
    steering_variation: float  # 1/m, sum of |change in command|
    saturated_percent: float  # % of time the command was at its limit
    rate_limited_percent: float  # % of time the steering was at its rate limit
    completion_time: float  # s
    rms_timing: float  # m along the path; only with time-based tracking
    compute_mean_ms: float
    compute_p99_ms: float


# Name and unit for display, in the same order as Metrics.
METRIC_LABELS = {
    "status": ("Status", ""),
    "rms_lateral": ("RMS lateral error", "m"),
    "max_lateral": ("Max lateral error", "m"),
    "rms_heading_deg": ("RMS heading error", "deg"),
    "curve_error": ("Mean error in curves (+ = inside)", "m"),
    "overshoot": ("Overshoot", "m"),
    "settling_distance": ("Settling distance", "m"),
    "steering_variation": ("Total steering variation", "1/m"),
    "saturated_percent": ("Command saturated", "% of time"),
    "rate_limited_percent": ("Steering rate limited", "% of time"),
    "completion_time": ("Completion time", "s"),
    "rms_timing": ("RMS timing error along the path", "m"),
    "compute_mean_ms": ("Compute time per step, mean", "ms"),
    "compute_p99_ms": ("Compute time per step, 99th percentile", "ms"),
}


def compute_metrics(run: RunResult, params: MetricParams = MetricParams()) -> Metrics:
    e = run.lateral_error
    in_curve = np.abs(run.kappa_ref) > params.curve_threshold
    finished = run.status in (Status.OK, Status.OSCILLATING)

    start = run.scenario.start.lateral_offset
    overshoot = max(0.0, float((-math.copysign(1, start) * e).max())) if start else math.nan

    outside = np.flatnonzero(np.abs(e) > params.settling_band)
    if not finished or (len(outside) and outside[-1] == len(e) - 1):
        settling = math.nan
    else:
        settling = float(run.s[outside[-1] + 1]) if len(outside) else 0.0

    return Metrics(
        status=run.status.value,
        rms_lateral=float(np.sqrt(np.mean(e**2))),
        max_lateral=float(np.abs(e).max()),
        rms_heading_deg=float(np.degrees(np.sqrt(np.mean(run.heading_error**2)))),
        curve_error=float(np.mean(e[in_curve] * np.sign(run.kappa_ref[in_curve]))) if in_curve.any() else math.nan,
        overshoot=overshoot,
        settling_distance=settling,
        steering_variation=float(np.abs(np.diff(run.u, prepend=0.0)).sum()),
        saturated_percent=float(100 * np.mean(np.abs(run.u) >= run.scenario.model.u_max - 1e-12)),
        rate_limited_percent=float(100 * run.rate_limited.mean()),
        completion_time=float(run.t[-1] + run.scenario.sim.control_period) if finished else math.nan,
        rms_timing=float(np.sqrt(np.mean(run.timing_error**2))),
        compute_mean_ms=float(1e3 * run.compute_time.mean()),
        compute_p99_ms=float(1e3 * np.percentile(run.compute_time, 99)),
    )
