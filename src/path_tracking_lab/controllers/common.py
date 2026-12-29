"""Small pieces shared by several controllers."""

from __future__ import annotations

from path_tracking_lab.controllers.base import PathPreview
from path_tracking_lab.observers.base import Estimate


class Integrator:
    """Integral with anti-windup.

    It pauses in two cases: when the command is already at its limit and the
    error would push it further, and when the error is larger than `band`, so
    that a big starting error does not fill it up.
    """

    def __init__(self) -> None:
        self.value = 0.0

    def add(self, error: float, dt: float, u_wanted: float, u_max: float, band: float = float("inf")) -> None:
        """`error` is positive when the command should go down, like lateral error."""
        pushing_further = abs(u_wanted) >= u_max and error * u_wanted < 0
        if not pushing_further and abs(error) <= band:
            self.value += error * dt


def curvature_ahead(estimate: Estimate, preview: PathPreview, seconds: float) -> float:
    """Path curvature where the vehicle will be in `seconds`.

    Steering answers late, so a bend has to be commanded early. If delay
    compensation already moved the state forward, that part is not added again.
    """
    return preview.ahead(estimate.v * max(seconds - estimate.lead, 0.0)).kappa


def curvature_slope(preview: PathPreview, distance: float = 0.0) -> float:
    """d(path curvature)/ds at `distance` ahead."""
    return (preview.ahead(distance + 0.1).kappa - preview.ahead(distance - 0.1).kappa) / 0.2


def lag_feedforward(estimate: Estimate, preview: PathPreview, tau: float, Td: float) -> float:
    """Command that makes a lagging, delayed steering follow the path curvature.

    A command sent now acts Td later, and to make kappa follow a changing
    reference through the lag it must be kappa_ref + tau * d(kappa_ref)/dt.
    """
    distance = estimate.v * max(Td - estimate.lead, 0.0)
    return preview.ahead(distance).kappa + tau * estimate.v * curvature_slope(preview, distance)
