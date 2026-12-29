"""PID and cascade control."""

from __future__ import annotations

import math
from dataclasses import dataclass

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.controllers.common import Integrator, curvature_ahead
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param


@dataclass(frozen=True)
class PIDParams:
    kp: float = param(0.08, 0.0, 1.0, "1/m^2", "Curvature per metre of lateral error")
    ki: float = param(0.001, 0.0, 0.02, "1/m^2/s", "Integral gain. Removes a steady offset, but costs damping")
    kd: float = param(0.8, 0.0, 5.0, "s/m^2", "Damping. Without it the loop cannot be stable")
    band: float = param(0.5, 0.05, 5.0, "m", "Only integrate when the lateral error is smaller than this")
    feedforward: float = param(1.0, 0.0, 1.0, "-", "Share of path curvature added")
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", "How early to command a bend. About tau + Td")


class PID(Controller):
    """PID on lateral error.

    The derivative comes from the heading error, d(e)/dt = v sin(heading error),
    which is far less noisy than differencing position measurements.
    """

    name = "pid"
    Params = PIDParams

    def reset(self) -> None:
        self.integral = Integrator()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, here = self.p, preview.here
        error_rate = estimate.v * math.sin(here.heading_error)
        u = p.feedforward * curvature_ahead(estimate, preview, p.feedforward_time)
        u -= p.kp * here.lateral_error + p.ki * self.integral.value + p.kd * error_rate
        self.integral.add(here.lateral_error, self.dt, u, self.model.u_max, p.band)
        return u


@dataclass(frozen=True)
class CascadeParams:
    k_lateral: float = param(0.2, 0.01, 2.0, "rad/m", "Outer loop: heading correction per metre of lateral error")
    ki_lateral: float = param(0.003, 0.0, 0.05, "rad/m/s", "Outer loop integral. Removes a steady offset")
    max_angle_deg: float = param(40.0, 5.0, 80.0, "deg", "Largest approach angle the outer loop may ask for")
    k_heading: float = param(0.4, 0.05, 3.0, "1/m", "Middle loop: curvature per radian of heading error")
    k_curvature: float = param(0.0, 0.0, 5.0, "-", "Inner loop: speeds up the steering. Needs an observer that provides kappa")
    band: float = param(0.5, 0.05, 5.0, "m", "Only integrate when the lateral error is smaller than this")
    feedforward: float = param(1.0, 0.0, 1.0, "-", "Share of path curvature added")
    feedforward_time: float = param(4.0, 0.0, 15.0, "s", "How early to command a bend. About tau + Td")


class Cascade(Controller):
    """Lateral error -> wanted heading -> wanted curvature -> command."""

    name = "cascade"
    Params = CascadeParams

    def reset(self) -> None:
        self.integral = Integrator()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, here = self.p, preview.here
        limit = math.radians(p.max_angle_deg)
        heading_wanted = -p.k_lateral * here.lateral_error - p.ki_lateral * self.integral.value
        heading_wanted = max(-limit, min(limit, heading_wanted))
        u = p.feedforward * curvature_ahead(estimate, preview, p.feedforward_time)
        u += p.k_heading * (heading_wanted - here.heading_error)
        if estimate.kappa is not None:
            u += p.k_curvature * (u - estimate.kappa)
        self.integral.add(here.lateral_error, self.dt, u, self.model.u_max, p.band)
        return u
