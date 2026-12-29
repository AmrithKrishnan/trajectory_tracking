"""Pure pursuit combined with LQR."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from path_tracking_lab.controllers.base import PathPreview
from path_tracking_lab.controllers.common import Integrator
from path_tracking_lab.controllers.pure_pursuit import pursue
from path_tracking_lab.controllers.state_feedback import LQRParams, StateFeedback
from path_tracking_lab.linear import discretise, error_model, lqr
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param
from path_tracking_lab.plant import clamp


@dataclass(frozen=True)
class PursuitInnerLQIParams:
    lookahead: float = param(5.0, 0.5, 20.0, "m", "Pure pursuit lookahead of the outer loop")
    max_curvature_error: float = param(0.05, 0.005, 0.5, "1/m", "Acceptable curvature error. Smaller pushes the steering harder")
    max_extra_command: float = param(0.05, 0.005, 0.5, "1/m", "Acceptable extra command. Smaller is calmer")
    max_integral: float = param(0.5, 0.02, 10.0, "s/m", "Acceptable accumulated curvature error. Large values turn the integral off")


class PursuitInnerLQI(StateFeedback):
    """Pure pursuit picks a curvature; an LQI loop makes the slow steering reach it."""

    name = "pursuit_inner_lqi"
    Params = PursuitInnerLQIParams

    def reset(self) -> None:
        super().reset()
        self.integral = Integrator()

    def design(self, v: float) -> None:
        p, tau = self.p, self.model.tau
        A, B = discretise(np.array([[-1 / tau, 0.0], [1.0, 0.0]]), np.array([[1 / tau], [0.0]]), self.dt)
        Q = np.diag([1 / p.max_curvature_error**2, 1 / p.max_integral**2])
        self.K = lqr(A, B, Q, 1 / p.max_extra_command**2)[0].tolist()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        assert estimate.kappa is not None
        wanted = pursue(estimate.x, estimate.y, estimate.psi, preview, self.p.lookahead)
        wanted = clamp(wanted, self.model.u_max)  # never chase a curvature the steering cannot hold
        error = estimate.kappa - wanted
        u = wanted - self.K[0] * error - self.K[1] * self.integral.value - (estimate.d or 0.0)
        self.integral.add(error, self.dt, u, self.model.u_max)
        return u


@dataclass(frozen=True)
class PursuitPlusLQRParams(LQRParams):
    lookahead: float = param(6.0, 0.5, 20.0, "m", "Lookahead of the nominal pure pursuit command")
    max_correction: float = param(0.03, 0.0, 0.2, "1/m", "The LQR part can never exceed this. 0 gives plain pure pursuit")


class PursuitPlusLQR(StateFeedback):
    """Pure pursuit does the work; LQR may only nudge the result."""

    name = "pursuit_plus_lqr"
    Params = PursuitPlusLQRParams

    def design(self, v: float) -> None:
        A, B = discretise(*error_model(v, self.model.tau), self.dt)
        self.K = lqr(A, B, *self.p.weights())[0].tolist()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        here, K = preview.here, self.K
        assert estimate.kappa is not None
        nominal = pursue(estimate.x, estimate.y, estimate.psi, preview, self.p.lookahead)
        correction = K[0] * here.lateral_error + K[1] * here.heading_error + K[2] * (estimate.kappa - here.kappa_ref)
        return nominal - clamp(correction + (estimate.d or 0.0), self.p.max_correction)
