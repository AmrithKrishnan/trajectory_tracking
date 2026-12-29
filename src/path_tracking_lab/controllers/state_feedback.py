"""Linear state feedback on [lateral error, heading error, curvature].

Gains are computed from the controller's model, never from the true plant. The
dead time is not part of the design: without delay compensation the real loop
has less stability margin than the design suggests.
"""

from __future__ import annotations

import math
from abc import abstractmethod
from dataclasses import dataclass

import numpy as np

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.controllers.common import Integrator, lag_feedforward
from path_tracking_lab.linear import discretise, error_model, lqr, place_poles
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param
from path_tracking_lab.paths import Array


class StateFeedback(Controller):
    """Recomputes its gains only when the speed has changed noticeably."""

    needs = frozenset({"kappa"})

    def reset(self) -> None:
        self._designed_for = 0.0

    @abstractmethod
    def design(self, v: float) -> None:
        """Compute gains for speed v and store them on self."""

    def update_design(self, v: float) -> None:
        v = max(v, 0.05)  # nothing can be steered at standstill
        if abs(v - self._designed_for) > 0.02 * v:
            self.design(v)
            self._designed_for = v


@dataclass(frozen=True)
class PolePlacementParams:
    frequency: float = param(0.2, 0.05, 2.0, "rad/s", "Speed of the main error dynamics")
    damping: float = param(0.8, 0.2, 2.0, "-", "Below 1 overshoots, 1 and above does not")
    third_pole: float = param(0.4, 0.05, 5.0, "1/s", "Speed of the remaining mode, mostly the steering")


class PolePlacement(StateFeedback):
    """You choose how the error should behave; the gains follow."""

    name = "pole_placement"
    Params = PolePlacementParams

    def design(self, v: float) -> None:
        p = self.p
        root = np.sqrt(complex(p.damping**2 - 1))
        poles = np.array([-p.frequency * (p.damping + root), -p.frequency * (p.damping - root), -p.third_pole])
        A, B = discretise(*error_model(v, self.model.tau), self.dt)
        self.K = place_poles(A, B, np.exp(poles * self.dt)).tolist()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        return tracking_law(self.K, estimate, preview, self.model.tau, self.model.Td)


def tracking_law(K: list[float], estimate: Estimate, preview: PathPreview, tau: float, Td: float) -> float:
    """Feedforward for the path, feedback for deviations, minus the bias if it is known."""
    here = preview.here
    assert estimate.kappa is not None
    feedback = K[0] * here.lateral_error + K[1] * here.heading_error + K[2] * (estimate.kappa - here.kappa_ref)
    return lag_feedforward(estimate, preview, tau, Td) - feedback - (estimate.d or 0.0)


@dataclass(frozen=True)
class LQRParams:
    """Weights are given as the deviation you would just accept (Bryson's rule)."""

    max_lateral: float = param(1.0, 0.05, 5.0, "m", "Acceptable lateral error. Smaller corrects harder")
    max_heading_deg: float = param(20.0, 1.0, 90.0, "deg", "Acceptable heading error. Smaller adds damping")
    max_curvature: float = param(0.2, 0.01, 1.0, "1/m", "Acceptable curvature deviation")
    max_command: float = param(0.1, 0.01, 1.0, "1/m", "Acceptable command. Smaller is calmer and slower")

    def weights(self) -> tuple[Array, float]:
        accepted = np.array([self.max_lateral, math.radians(self.max_heading_deg), self.max_curvature])
        return np.diag(1 / accepted**2), 1 / self.max_command**2


class LQR(StateFeedback):
    """Plain regulator: drives error, heading error and curvature to zero.

    It does not know that a bend needs steady curvature, so it runs wide in
    bends. That is the point of comparing it with lqr_feedforward.
    """

    name = "lqr"
    Params = LQRParams

    def design(self, v: float) -> None:
        Q, R = self.p.weights()
        self.A, self.B = discretise(*error_model(v, self.model.tau), self.dt)
        K, self.P = lqr(self.A, self.B, Q, R)
        self.K = K.tolist()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        here, K = preview.here, self.K
        assert estimate.kappa is not None
        feedback = K[0] * here.lateral_error + K[1] * here.heading_error + K[2] * estimate.kappa
        return -feedback - (estimate.d or 0.0)


class LQRFeedforward(LQR):
    """LQR on deviations from the path, plus a command that anticipates lag and delay."""

    name = "lqr_feedforward"

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        return tracking_law(self.K, estimate, preview, self.model.tau, self.model.Td)


@dataclass(frozen=True)
class LQIParams(LQRParams):
    max_integral: float = param(20.0, 0.5, 200.0, "m s", "Acceptable accumulated error. Smaller removes offsets faster")
    band: float = param(0.5, 0.05, 5.0, "m", "Only integrate when the lateral error is smaller than this")


class LQI(StateFeedback):
    """LQR with the integral of lateral error as a fourth state."""

    name = "lqi"
    Params = LQIParams

    def reset(self) -> None:
        super().reset()
        self.integral = Integrator()

    def design(self, v: float) -> None:
        Q, R = self.p.weights()
        A, B = error_model(v, self.model.tau)
        A = np.block([[A, np.zeros((3, 1))], [np.eye(1, 4)]])  # d(integral)/dt = lateral error
        B = np.vstack([B, [[0.0]]])
        Q = np.diag([*np.diag(Q), 1 / self.p.max_integral**2])
        self.K = lqr(*discretise(A, B, self.dt), Q, R)[0].tolist()

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        u = tracking_law(self.K, estimate, preview, self.model.tau, self.model.Td) - self.K[3] * self.integral.value
        self.integral.add(preview.here.lateral_error, self.dt, u, self.model.u_max, self.p.band)
        return u


@dataclass(frozen=True)
class PreviewLQRParams(LQRParams):
    preview_time: float = param(10.0, 0.0, 40.0, "s", "How far ahead the path is taken into account")


class PreviewLQR(LQR):
    """Weighs all upcoming curvature changes, not just the current one.

    Written in deviations from the path, each upcoming change of path curvature
    is a disturbance known in advance. LQR theory gives the best reaction to
    each: a gain that fades with distance. It may start turning before the bend.
    """

    name = "preview_lqr"
    Params = PreviewLQRParams

    def design(self, v: float) -> None:
        super().design(v)
        _, R = self.p.weights()
        A, B, P = self.A, self.B, self.P
        closed_loop = A - B @ np.array([self.K])
        effort = R + float((B.T @ P @ B)[0, 0])
        carried = P[:, 2]  # a change of path curvature enters through the third state
        gains = []
        for _ in range(round(self.p.preview_time / self.dt)):
            gains.append(float(B[:, 0] @ carried) / effort)
            carried = closed_loop.T @ carried
        self.preview_gains = np.array(gains)

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        self.update_design(estimate.v)
        here, K, path = preview.here, self.K, preview.path
        assert estimate.kappa is not None
        # A command sent now meets the path one dead time further on.
        start = here.s + estimate.v * max(self.model.Td - estimate.lead, 0.0)
        s = start + estimate.v * self.dt * np.arange(len(self.preview_gains) + 1)
        upcoming = np.interp(s, path.s, path.kappa)
        changes = upcoming[:-1] - upcoming[1:]
        feedback = K[0] * here.lateral_error + K[1] * here.heading_error + K[2] * (estimate.kappa - here.kappa_ref)
        return float(upcoming[0]) - feedback - float(self.preview_gains @ changes) - (estimate.d or 0.0)
