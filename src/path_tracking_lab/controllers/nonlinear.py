"""Controllers built on the nonlinear error model. All need a curvature estimate.

With lateral error e, heading error q and speed v:
    e_dot     = v sin(q)
    q_dot     = v (kappa - c)          c = path curvature as seen by the vehicle
    kappa_dot = (u + d - kappa) / tau
If the observer estimates the bias d, it is cancelled; otherwise it is ignored.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.controllers.common import curvature_slope
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param


class ErrorState:
    """Lateral error and its first two time derivatives, z1, z2 and z3."""

    def __init__(self, estimate: Estimate, preview: PathPreview, tau: float) -> None:
        assert estimate.kappa is not None
        here = preview.here
        self.kappa, self.d, self.tau = estimate.kappa, estimate.d or 0.0, tau
        self.v = max(estimate.v, 0.05)  # nothing can be steered at standstill
        self.heading_error = here.heading_error
        self.sin = math.sin(here.heading_error)
        # At 90 degrees steering has no effect on e_dot; stay away from dividing by 0.
        self.cos = max(math.cos(here.heading_error), 0.3)
        self.path_turn = here.kappa_ref * self.cos / max(1 - here.kappa_ref * here.lateral_error, 0.2)
        self.path_turn_rate = self.v * curvature_slope(preview)
        self.z1 = here.lateral_error
        self.z2 = self.v * self.sin
        self.z3 = self.v**2 * self.cos * (self.kappa - self.path_turn)

    def command_for(self, z3_dot: float) -> float:
        """The command that produces a wanted third derivative of lateral error."""
        turning = self.v**3 * self.sin * (self.kappa - self.path_turn) ** 2
        kappa_dot = self.path_turn_rate + (z3_dot + turning) / (self.v**2 * self.cos)
        return self.kappa + self.tau * kappa_dot - self.d


@dataclass(frozen=True)
class FeedbackLinearisationParams:
    pole: float = param(0.2, 0.05, 2.0, "1/s", "Speed of the resulting error dynamics (three equal poles)")


class FeedbackLinearisation(Controller):
    """Cancels the nonlinear terms, leaving a linear system with chosen poles."""

    name = "feedback_linearisation"
    Params = FeedbackLinearisationParams
    needs = frozenset({"kappa"})

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        z, a = ErrorState(estimate, preview, self.model.tau), self.p.pole
        return z.command_for(-(a**3) * z.z1 - 3 * a**2 * z.z2 - 3 * a * z.z3)


@dataclass(frozen=True)
class BacksteppingParams:
    k_lateral: float = param(0.15, 0.01, 2.0, "1/m", "Step 1: approach angle per metre of lateral error")
    k_heading: float = param(0.25, 0.02, 3.0, "1/m", "Step 2: how fast the heading follows the approach angle")
    k_curvature: float = param(0.4, 0.0, 5.0, "1/s", "Step 3: how fast the curvature follows its target")
    weight: float = param(0.02, 0.0, 1.0, "1/m^2", "Trade-off between lateral and heading error in the energy function")
    filter_time: float = param(1.0, 0.1, 10.0, "s", "Smooths the curvature target so that it can be differentiated")


class Backstepping(Controller):
    """Builds the controller one state at a time, keeping an energy function falling.

    Energy = e^2/2 + (heading mismatch)^2/(2 weight). The last step would need the
    derivative of the curvature target; a filter supplies it ("dynamic surface").
    """

    name = "backstepping"
    Params = BacksteppingParams
    needs = frozenset({"kappa"})

    def reset(self) -> None:
        self.target: float | None = None

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        p, z = self.p, ErrorState(estimate, preview, self.model.tau)
        # Step 1: if the heading were ours to choose, this angle shrinks e.
        angle = -math.atan(p.k_lateral * z.z1)
        angle_rate = -p.k_lateral * z.z2 / (1 + (p.k_lateral * z.z1) ** 2)
        mismatch = z.heading_error - angle
        # Step 2: curvature that turns the heading there. The coupling term
        # cancels the energy that the mismatch feeds into e.
        ratio = (z.sin - math.sin(angle)) / mismatch if abs(mismatch) > 1e-6 else math.cos(angle)
        wanted = z.path_turn + angle_rate / z.v - p.weight * z.z1 * ratio - p.k_heading * mismatch
        # Step 3: the steering lag.
        if self.target is None:
            self.target = wanted
        target_rate = (wanted - self.target) / p.filter_time
        u = z.kappa + z.tau * (target_rate - p.k_curvature * (z.kappa - self.target)) - z.d
        self.target += (wanted - self.target) * (1 - math.exp(-self.dt / p.filter_time))
        return u


@dataclass(frozen=True)
class SlidingModeParams:
    slope: float = param(0.15, 0.02, 2.0, "1/s", "How fast errors shrink once on the sliding surface")
    authority: float = param(0.1, 0.0, 0.5, "1/m", "Size of the switching command. Must exceed the disturbance")
    boundary: float = param(0.1, 0.001, 0.5, "1/m", "Width of the smooth zone. Narrower rejects more but chatters")


def surface(z: ErrorState, slope: float) -> tuple[float, float]:
    """Distance from the sliding surface, in curvature units, and the z3_dot that keeps it constant."""
    distance = (z.z3 + 2 * slope * z.z2 + slope**2 * z.z1) / z.v**2
    return distance, -2 * slope * z.z3 - slope**2 * z.z2


class SlidingMode(Controller):
    """Drives the state onto a surface where the error decays, then holds it there."""

    name = "sliding_mode"
    Params = SlidingModeParams
    needs = frozenset({"kappa"})

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        z = ErrorState(estimate, preview, self.model.tau)
        distance, hold = surface(z, self.p.slope)
        switching = max(-1.0, min(1.0, distance / self.p.boundary))
        return z.command_for(hold) - self.p.authority * switching


@dataclass(frozen=True)
class SuperTwistingParams:
    slope: float = param(0.15, 0.02, 2.0, "1/s", "How fast errors shrink once on the sliding surface")
    k1: float = param(0.15, 0.0, 1.0, "1/sqrt(m)", "Square-root term. Pulls towards the surface")
    k2: float = param(0.002, 0.0, 0.1, "1/m/s", "Integral of the sign. Cancels a steady disturbance")


class SuperTwisting(Controller):
    """Sliding mode whose switching is hidden inside an integral, so the command is continuous."""

    name = "super_twisting"
    Params = SuperTwistingParams
    needs = frozenset({"kappa"})

    def reset(self) -> None:
        self.integral = 0.0

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        z = ErrorState(estimate, preview, self.model.tau)
        distance, hold = surface(z, self.p.slope)
        side = math.copysign(1.0, distance)
        u = z.command_for(hold) - self.p.k1 * math.sqrt(abs(distance)) * side - self.integral
        if abs(u) < self.model.u_max or side * u > 0:  # anti-windup
            self.integral += self.p.k2 * side * self.dt
        return u
