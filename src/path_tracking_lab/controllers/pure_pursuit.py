"""Pure pursuit with a fixed lookahead. See docs/algorithms/pure_pursuit.md."""

from __future__ import annotations

import math
from dataclasses import dataclass

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.params import param


@dataclass(frozen=True)
class PurePursuitParams:
    lookahead: float = param(
        5.0, 0.5, 20.0, "m", "Distance to the goal point. Longer is calmer but cuts corners and reacts late"
    )


class PurePursuit(Controller):
    name = "pure_pursuit"
    Params = PurePursuitParams

    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        goal = preview.goal_point(estimate.x, estimate.y, self.p.lookahead)
        dx, dy = goal.x - estimate.x, goal.y - estimate.y
        sideways = -math.sin(estimate.psi) * dx + math.cos(estimate.psi) * dy
        # Curvature of the arc that starts along our heading and hits the goal.
        # Normally dx^2 + dy^2 is lookahead^2; using the real distance keeps the
        # geometry right when the goal point is a fallback.
        return 2 * sideways / max(dx * dx + dy * dy, 1e-6)
