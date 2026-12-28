"""Where am I relative to the path?

Sign conventions, used everywhere:
    lateral error > 0   the vehicle is to the LEFT of the path
    heading error > 0   the vehicle points to the LEFT of the path direction
    curvature > 0       turning left
"""

from __future__ import annotations

import math
from typing import NamedTuple

from path_tracking_lab.paths import Path


def wrap_angle(angle: float) -> float:
    """Bring an angle into [-pi, pi]."""
    return math.remainder(angle, 2 * math.pi)


class Projection(NamedTuple):
    s: float  # arc length of the closest path point
    lateral_error: float
    heading_error: float
    kappa_ref: float  # path curvature there


class Projector:
    """Finds the closest path point, searching only near the previous one.

    A global search would jump to the other branch where the figure-eight
    crosses itself. The window is much longer than the distance driven in one
    control step, but short compared with a loop.
    """

    def __init__(self, path: Path, s_start: float = 0.0, back: float = 1.0, ahead: float = 2.0) -> None:
        self.path = path
        self.s = s_start
        self.back = back
        self.ahead = ahead

    def update(self, x: float, y: float, psi: float) -> Projection:
        path = self.path
        lo = path.index(self.s - self.back)
        hi = path.index(self.s + self.ahead) + 2
        distance_squared = (path.x[lo:hi] - x) ** 2 + (path.y[lo:hi] - y) ** 2
        i = lo + int(distance_squared.argmin())

        # Refine between samples: move along the tangent by the leftover offset.
        tangent = float(path.psi[i])
        along = math.cos(tangent) * (x - path.x[i]) + math.sin(tangent) * (y - path.y[i])
        self.s = float(path.s[i]) + max(-path.ds, min(path.ds, along))

        ref = path.at(self.s)
        lateral = -math.sin(ref.psi) * (x - ref.x) + math.cos(ref.psi) * (y - ref.y)
        return Projection(self.s, lateral, wrap_angle(psi - ref.psi), ref.kappa)
