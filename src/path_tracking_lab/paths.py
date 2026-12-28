"""Reference paths, parameterised by arc length s (distance along the path).

Every path becomes the same thing: a table of x, y, heading and curvature
sampled every 2 cm. Lookups interpolate linearly between samples, which costs
less than 0.01 mm of position error at the curvatures used here.

The table continues in a straight line for 40 m before the start and after the
end. This way a lookahead point or prediction horizon that runs past the end of
the path still gets a sensible answer, with no special cases elsewhere.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import ClassVar, NamedTuple

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.interpolate import CubicSpline

from path_tracking_lab.params import param

Array = NDArray[np.float64]

SPACING = 0.02  # m between samples
TAIL = 40.0  # m of straight line added at each end


class PathPoint(NamedTuple):
    s: float
    x: float
    y: float
    psi: float  # heading, continuous (not wrapped at +-pi)
    kappa: float  # curvature, positive when turning left


class Path:
    """A sampled path. Valid for s from -TAIL to length + TAIL."""

    def __init__(self, s: Array, x: Array, y: Array, psi: Array, kappa: Array) -> None:
        """Arrays must be uniformly spaced in s, starting at s = 0."""
        self.length = float(s[-1])
        self.ds = float(s[1] - s[0])
        n = math.ceil(TAIL / self.ds)
        before = np.arange(-n, 0) * self.ds
        after = np.arange(1, n + 1) * self.ds
        zeros = np.zeros(n)

        self.s: Array = np.concatenate([before, s, self.length + after])
        self.x: Array = np.concatenate([x[0] + before * np.cos(psi[0]), x, x[-1] + after * np.cos(psi[-1])])
        self.y: Array = np.concatenate([y[0] + before * np.sin(psi[0]), y, y[-1] + after * np.sin(psi[-1])])
        self.psi: Array = np.concatenate([zeros + psi[0], psi, zeros + psi[-1]])
        self.kappa: Array = np.concatenate([zeros, kappa, zeros])
        self.on_path = slice(n, n + len(s))  # the samples that are not tails

    def index(self, s: float) -> int:
        """Index of the sample at or just before s, clipped to the table."""
        return min(max(int((s - self.s[0]) / self.ds), 0), len(self.s) - 2)

    def at(self, s: float) -> PathPoint:
        """Position, heading and curvature at arc length s."""
        i = self.index(s)
        f = min(max((s - self.s[i]) / self.ds, 0.0), 1.0)

        def between(a: Array) -> float:
            return float(a[i] + f * (a[i + 1] - a[i]))

        return PathPoint(s, between(self.x), between(self.y), between(self.psi), between(self.kappa))


# --- Two ways to construct a path -------------------------------------------


def from_curvature(kappa_of_s: Callable[[Array], Array], length: float) -> Path:
    """Integrate a curvature profile: curvature -> heading -> position."""
    n = max(int(math.ceil(length / SPACING)), 2)
    s = np.linspace(0.0, length, n + 1)
    ds = s[1]
    kappa = np.asarray(kappa_of_s(s), dtype=float)
    kappa_mid = np.asarray(kappa_of_s(s[:-1] + ds / 2), dtype=float)

    # Simpson's rule for heading; its half-step values then feed Simpson's rule
    # for position.
    psi = np.concatenate([[0.0], np.cumsum(ds / 6 * (kappa[:-1] + 4 * kappa_mid + kappa[1:]))])
    psi_mid = psi[:-1] + ds / 24 * (5 * kappa[:-1] + 8 * kappa_mid - kappa[1:])

    def integrate(f: Callable[[Array], Array]) -> Array:
        return np.concatenate([[0.0], np.cumsum(ds / 6 * (f(psi[:-1]) + 4 * f(psi_mid) + f(psi[1:])))])

    return Path(s, integrate(np.cos), integrate(np.sin), psi, kappa)


def from_curve(curve: Callable[[Array], tuple[Array, ...]], end: float) -> Path:
    """Convert a curve given in some parameter q in [0, end] to arc length.

    `curve(q)` returns x, y and their first and second derivatives in q:
    (x, y, dx, dy, ddx, ddy).
    """
    q = np.linspace(0.0, end, 20001)
    _, _, dx, dy, _, _ = curve(q)
    speed = np.hypot(dx, dy)  # metres of path per unit of q
    if speed.min() < 1e-9:
        raise ValueError("the curve stops moving somewhere, e.g. repeated waypoints")
    s_of_q = np.concatenate([[0.0], np.cumsum((speed[1:] + speed[:-1]) / 2 * np.diff(q))])

    length = float(s_of_q[-1])
    s = np.linspace(0.0, length, max(int(math.ceil(length / SPACING)), 2) + 1)
    x, y, dx, dy, ddx, ddy = curve(np.interp(s, s_of_q, q))
    psi = np.unwrap(np.arctan2(dy, dx))
    kappa = (dx * ddy - dy * ddx) / np.hypot(dx, dy) ** 3
    return Path(s, x, y, psi, kappa)


def spline_path(waypoints: ArrayLike) -> Path:
    """Smooth cubic spline through a list of (x, y) waypoints, in order."""
    points = np.asarray(waypoints, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3:
        raise ValueError("need at least 3 waypoints, each an (x, y) pair")
    gaps = np.hypot(*np.diff(points, axis=0).T)
    if gaps.min() < 1e-6:
        raise ValueError("two neighbouring waypoints are identical")
    # Straight-line distance between waypoints is a good spline parameter: it
    # is already close to arc length, which avoids loops and overshoot.
    q = np.concatenate([[0.0], np.cumsum(gaps)])
    spline = CubicSpline(q, points, bc_type="natural")

    def curve(q: Array) -> tuple[Array, ...]:
        position, first, second = spline(q), spline(q, 1), spline(q, 2)
        return (*position.T, *first.T, *second.T)

    return from_curve(curve, float(q[-1]))


# --- The path catalogue -----------------------------------------------------
# Each class declares its sliders and knows how to build itself.
# `start_offset` is the sideways start error that makes the path interesting.


@dataclass(frozen=True)
class Straight:
    start_offset: ClassVar[float] = 1.0
    length: float = param(80.0, 20.0, 300.0, "m", "Length of the line")

    def build(self) -> Path:
        return from_curvature(np.zeros_like, self.length)


@dataclass(frozen=True)
class Circle:
    """Starts on the circle, so curvature is needed instantly at s = 0."""

    start_offset: ClassVar[float] = 0.0
    radius: float = param(10.0, 5.0, 50.0, "m", "Circle radius")
    laps: float = param(1.0, 0.25, 5.0, "-", "Number of laps")

    def build(self) -> Path:
        return from_curvature(lambda s: np.full_like(s, 1 / self.radius), 2 * math.pi * self.radius * self.laps)


@dataclass(frozen=True)
class SCurve:
    """A left bend then a right bend: one sine wave of curvature."""

    start_offset: ClassVar[float] = 0.0
    peak_curvature: float = param(0.12, 0.01, 0.3, "1/m", "Largest curvature in the bends")
    bend_length: float = param(40.0, 10.0, 100.0, "m", "Length of both bends together")
    straight: float = param(10.0, 0.0, 50.0, "m", "Straight before and after the bends")

    def build(self) -> Path:
        def kappa(s: Array) -> Array:
            q = (s - self.straight) / self.bend_length
            return np.where((q > 0) & (q < 1), self.peak_curvature * np.sin(2 * np.pi * q), 0.0)

        return from_curvature(kappa, self.bend_length + 2 * self.straight)


@dataclass(frozen=True)
class LaneChange:
    """Sideways shift with zero heading and curvature at both ends."""

    start_offset: ClassVar[float] = 0.0
    shift: float = param(3.5, 0.5, 10.0, "m", "Sideways distance")
    change_length: float = param(15.0, 5.0, 60.0, "m", "Forward distance used for the shift")
    straight: float = param(10.0, 0.0, 50.0, "m", "Straight before and after")

    def build(self) -> Path:
        def curve(x: Array) -> tuple[Array, ...]:
            length = self.change_length
            q = np.clip((x - self.straight) / length, 0.0, 1.0)
            y = self.shift * q**3 * (10 - 15 * q + 6 * q**2)
            dy = self.shift / length * 30 * q**2 * (1 - q) ** 2
            ddy = self.shift / length**2 * 60 * q * (1 - q) * (1 - 2 * q)
            return x, y, np.ones_like(x), dy, np.zeros_like(x), ddy

        return from_curve(curve, self.change_length + 2 * self.straight)


@dataclass(frozen=True)
class Clothoid:
    """A turn whose curvature ramps up linearly, then back down."""

    start_offset: ClassVar[float] = 0.0
    peak_curvature: float = param(0.12, 0.01, 0.3, "1/m", "Curvature at the middle of the turn")
    ramp_length: float = param(15.0, 2.0, 60.0, "m", "Length of each curvature ramp")
    straight: float = param(10.0, 0.0, 50.0, "m", "Straight before and after")

    def build(self) -> Path:
        a, r = self.straight, self.ramp_length
        length = 2 * (a + r)
        return from_curvature(
            lambda s: np.interp(s, [a, a + r, a + 2 * r], [0.0, self.peak_curvature, 0.0]), length
        )


@dataclass(frozen=True)
class FigureEight:
    """Bernoulli's lemniscate. Peak curvature is 3 / half_width."""

    start_offset: ClassVar[float] = 0.0
    half_width: float = param(25.0, 15.0, 80.0, "m", "Distance from the crossing to the far end of a loop")
    laps: int = param(1, 1, 5, "-", "Number of laps")

    def build(self) -> Path:
        a = self.half_width

        def curve(q: Array) -> tuple[Array, ...]:
            q = q - np.pi / 2  # start at the crossing point
            sin, cos = np.sin(q), np.cos(q)
            # x = a cos / (1 + sin^2), y = x sin. Differentiated by hand with g = 1 + sin^2.
            g, dg, ddg = 1 + sin**2, 2 * sin * cos, 2 * (cos**2 - sin**2)
            x = a * cos / g
            dx = (-a * sin - x * dg) / g
            ddx = (-a * cos - 2 * dx * dg - x * ddg) / g
            y = x * sin
            dy = dx * sin + x * cos
            ddy = ddx * sin + 2 * dx * cos - x * sin
            return x, y, dx, dy, ddx, ddy

        return from_curve(curve, 2 * np.pi * self.laps)


DEFAULT_WAYPOINTS = ((0.0, 0.0), (15.0, 2.0), (30.0, 10.0), (45.0, 10.0), (60.0, 2.0), (80.0, 0.0))


@dataclass(frozen=True)
class Spline:
    start_offset: ClassVar[float] = 0.0
    waypoints: tuple[tuple[float, float], ...] = DEFAULT_WAYPOINTS

    def build(self) -> Path:
        return spline_path(self.waypoints)


PATHS = {
    "straight": Straight,
    "circle": Circle,
    "s_curve": SCurve,
    "lane_change": LaneChange,
    "clothoid": Clothoid,
    "figure_eight": FigureEight,
    "spline": Spline,
}


# --- Can the vehicle drive it? ----------------------------------------------


@dataclass(frozen=True)
class Feasibility:
    peak_curvature: float  # 1/m
    peak_command: float  # 1/m, command needed to follow the path perfectly
    peak_curvature_rate: float  # 1/m/s
    feasible: bool


def feasibility(path: Path, v: float, tau: float, u_max: float, kappa_rate_max: float, d: float = 0.0) -> Feasibility:
    """Check a path against the steering limits.

    Turning the lag equation around, following the path exactly needs
        u = kappa + tau * v * dkappa/ds - d
    so a path can be too hard even if its curvature is below the limit.
    Not covered: a curvature jump at s = 0, as on the circle. No vehicle with
    a steering lag can follow that exactly.
    """
    kappa = path.kappa[path.on_path]
    kappa_rate = v * np.gradient(kappa, path.ds)
    command = kappa + tau * kappa_rate - d
    peak_command = float(np.abs(command).max())
    peak_rate = float(np.abs(kappa_rate).max())
    return Feasibility(
        peak_curvature=float(np.abs(kappa).max()),
        peak_command=peak_command,
        peak_curvature_rate=peak_rate,
        feasible=peak_command <= u_max and peak_rate <= kappa_rate_max,
    )
