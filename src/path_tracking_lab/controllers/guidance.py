"""Guidance laws: turn lateral error into a wanted heading, then steer to it."""

from __future__ import annotations

import math
from dataclasses import dataclass

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.controllers.common import curvature_ahead
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param

FF_TIME = "How early to command a bend. About tau + Td"


@dataclass(frozen=True)
class StanleyParams:
    k: float = param(0.1, 0.005, 1.0, "1/s", "Lateral error gain. Higher closes the error faster with less damping")
    wheelbase: float = param(4.0, 0.5, 10.0, "m", "Distance from the reference point to a virtual front axle. Longer is calmer")
    softening: float = param(0.0, 0.0, 1.0, "m/s", "Keeps the gain finite at very low speed")
    feedforward: float = param(1.0, 0.0, 1.0, "-", "Share of path curvature added. The original Stanley law has 0")
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", FF_TIME)


class Stanley(Controller):
    """Steers a virtual front wheel along the path plus a correction for its lateral error."""

    name = "stanley"
    Params = StanleyParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, here = self.p, preview.here
        front_error = here.lateral_error + p.wheelbase * math.sin(here.heading_error)
        wheel_angle = -here.heading_error - math.atan2(p.k * front_error, estimate.v + p.softening)
        wheel_angle = max(-1.2, min(1.2, wheel_angle))  # tan() blows up at 90 degrees
        return math.tan(wheel_angle) / p.wheelbase + p.feedforward * curvature_ahead(estimate, preview, p.feedforward_time)


@dataclass(frozen=True)
class LineOfSightParams:
    lookahead: float = param(5.0, 0.5, 20.0, "m", "Aim at the path this far ahead. Shorter approaches more steeply")
    k_heading: float = param(0.4, 0.05, 3.0, "1/m", "Curvature commanded per radian of heading error")
    feedforward: float = param(1.0, 0.0, 1.0, "-", "Share of path curvature added")
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", FF_TIME)


class LineOfSight(Controller):
    name = "line_of_sight"
    Params = LineOfSightParams

    def aim(self, lateral_error: float) -> float:
        """Wanted heading relative to the path."""
        return -math.atan2(lateral_error, self.p.lookahead)

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, here = self.p, preview.here
        turn = self.aim(here.lateral_error) - here.heading_error
        return p.k_heading * turn + p.feedforward * curvature_ahead(estimate, preview, p.feedforward_time)


@dataclass(frozen=True)
class IntegralLineOfSightParams(LineOfSightParams):
    sigma: float = param(0.05, 0.0, 1.0, "m/s", "Integral strength. Higher removes a steady offset faster, with less damping")


class IntegralLineOfSight(LineOfSight):
    """The integral slows itself down at large errors, so it needs little extra anti-windup."""

    name = "integral_line_of_sight"
    Params = IntegralLineOfSightParams

    def reset(self) -> None:
        self.integral = 0.0

    def aim(self, lateral_error: float) -> float:
        lookahead = self.p.lookahead
        shifted = lateral_error + self.p.sigma * self.integral
        self.integral += self.dt * lookahead * lateral_error / (shifted**2 + lookahead**2)
        return -math.atan2(shifted, lookahead)


@dataclass(frozen=True)
class VectorFieldParams:
    approach_deg: float = param(60.0, 10.0, 90.0, "deg", "Approach angle when far from the path")
    k_path: float = param(0.3, 0.02, 3.0, "1/m", "How sharply the field bends onto the path")
    k_heading: float = param(0.4, 0.05, 3.0, "1/m", "Curvature commanded per radian of heading error")
    feedforward: float = param(1.0, 0.0, 1.0, "-", "Share of path curvature added")
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", FF_TIME)


class VectorField(Controller):
    """Every point around the path has a wanted heading. Follow that field.

    Unlike line of sight, it also steers along with the field's own bending.
    """

    name = "vector_field"
    Params = VectorFieldParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, here = self.p, preview.here
        scale = math.radians(p.approach_deg) * 2 / math.pi
        aim = -scale * math.atan(p.k_path * here.lateral_error)
        # How fast the wanted heading itself turns per metre driven.
        field_bend = -scale * p.k_path / (1 + (p.k_path * here.lateral_error) ** 2) * math.sin(here.heading_error)
        feedforward = p.feedforward * curvature_ahead(estimate, preview, p.feedforward_time)
        return p.k_heading * (aim - here.heading_error) + field_bend + feedforward
