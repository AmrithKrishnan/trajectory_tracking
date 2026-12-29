"""The pure pursuit family. See docs/algorithms/ for each one."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.controllers.common import Integrator, curvature_ahead
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param


def pursue(x: float, y: float, psi: float, preview: PathPreview, lookahead: float) -> float:
    """Curvature of the arc that starts along our heading and hits the goal point."""
    goal = preview.goal_point(x, y, lookahead)
    dx, dy = goal.x - x, goal.y - y
    sideways = -math.sin(psi) * dx + math.cos(psi) * dy
    # Normally dx^2 + dy^2 is lookahead^2; using the real distance keeps the
    # geometry right when the goal point is a fallback.
    return 2 * sideways / max(dx * dx + dy * dy, 1e-6)


def sharpest_ahead(preview: PathPreview, distance: float) -> float:
    """Largest path curvature between here and `distance` ahead."""
    path = preview.path
    window = slice(path.index(preview.here.s), path.index(preview.here.s + distance) + 1)
    return float(np.abs(path.kappa[window]).max())


@dataclass(frozen=True)
class PurePursuitParams:
    lookahead: float = param(
        5.0, 0.5, 20.0, "m", "Distance to the goal point. Longer is calmer but cuts corners and reacts late"
    )


class PurePursuit(Controller):
    name = "pure_pursuit"
    Params = PurePursuitParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        return pursue(estimate.x, estimate.y, estimate.psi, preview, self.p.lookahead)


@dataclass(frozen=True)
class AdaptivePurePursuitParams:
    lookahead_time: float = param(10.0, 2.0, 40.0, "s", "Lookahead on a straight, in seconds of driving")
    curvature_gain: float = param(3.0, 0.0, 30.0, "m", "How much bends shorten the lookahead. 0 turns this off")
    lookahead_min: float = param(3.5, 0.5, 20.0, "m", "Never look closer than this")
    lookahead_max: float = param(12.0, 1.0, 40.0, "m", "Never look further than this")


class AdaptivePurePursuit(Controller):
    """Looks further when fast, closer in bends."""

    name = "adaptive_pure_pursuit"
    Params = AdaptivePurePursuitParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p = self.p
        on_straight = p.lookahead_time * estimate.v
        wanted = on_straight / (1 + p.curvature_gain * sharpest_ahead(preview, on_straight))
        lookahead = max(p.lookahead_min, min(p.lookahead_max, wanted))
        return pursue(estimate.x, estimate.y, estimate.psi, preview, lookahead)


@dataclass(frozen=True)
class IntegralPurePursuitParams(PurePursuitParams):
    ki: float = param(0.001, 0.0, 0.02, "1/m^2/s", "Integral gain. Removes a steady offset, but costs damping")
    band: float = param(0.5, 0.05, 5.0, "m", "Only integrate when the lateral error is smaller than this")


class IntegralPurePursuit(Controller):
    name = "integral_pure_pursuit"
    Params = IntegralPurePursuitParams

    def reset(self) -> None:
        self.integral = Integrator()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        pursuit = pursue(estimate.x, estimate.y, estimate.psi, preview, self.p.lookahead)
        u = pursuit - self.p.ki * self.integral.value
        self.integral.add(preview.here.lateral_error, self.dt, u, self.model.u_max, self.p.band)
        return u


@dataclass(frozen=True)
class FeedforwardPurePursuitParams(PurePursuitParams):
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", "How early to command a bend. About tau + Td")


class FeedforwardPurePursuit(Controller):
    """Path curvature from the map, pure pursuit only for the errors.

    Pure pursuit on a bend already commands the path curvature, so adding a
    feedforward on top would count it twice. Instead, subtract what pure pursuit
    would command from a perfect position on the path. What is left reacts to
    errors only.
    """

    name = "feedforward_pure_pursuit"
    Params = FeedforwardPurePursuitParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        lookahead = self.p.lookahead
        actual = pursue(estimate.x, estimate.y, estimate.psi, preview, lookahead)
        ideal = preview.ahead(0.0)
        if_perfect = pursue(ideal.x, ideal.y, ideal.psi, preview, lookahead)
        return curvature_ahead(estimate, preview, self.p.feedforward_time) + (actual - if_perfect)


@dataclass(frozen=True)
class RegulatedPurePursuitParams:
    lookahead_time: float = param(10.0, 2.0, 40.0, "s", "Lookahead in seconds of driving, so it shrinks when slowing down")
    lookahead_min: float = param(2.0, 0.5, 20.0, "m", "Never look closer than this")
    slow_radius: float = param(15.0, 1.0, 60.0, "m", "Slow down in bends tighter than this radius")
    slow_ahead: float = param(3.0, 0.0, 20.0, "m", "Start slowing this far before the bend")
    min_speed_fraction: float = param(0.4, 0.1, 1.0, "-", "Lowest speed as a fraction of normal")


class RegulatedPurePursuit(Controller):
    """Slows down in bends. More accurate, but takes longer: compare completion times."""

    name = "regulated_pure_pursuit"
    Params = RegulatedPurePursuitParams

    def reset(self) -> None:
        self.speed: float | None = None

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p = self.p
        bend = sharpest_ahead(preview, p.slow_ahead) * p.slow_radius  # above 1 means tighter than slow_radius
        self.speed = self.model.v * max(p.min_speed_fraction, 1 / max(bend, 1.0))
        lookahead = max(p.lookahead_min, p.lookahead_time * estimate.v)
        return pursue(estimate.x, estimate.y, estimate.psi, preview, lookahead)

    def speed_request(self) -> float | None:
        return self.speed
