"""Common controller interface: estimate and path preview in, curvature command out."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, ClassVar

import numpy as np

from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.paths import Path, PathPoint
from path_tracking_lab.plant import ModelParams
from path_tracking_lab.projection import Projection


@dataclass(frozen=True)
class PathPreview:
    """The path as seen from the vehicle's estimated position."""

    path: Path
    here: Projection

    def ahead(self, distance: float) -> PathPoint:
        """The path point `distance` metres further along the path."""
        return self.path.at(self.here.s + distance)

    def goal_point(self, x: float, y: float, radius: float) -> PathPoint:
        """First path point ahead that is `radius` away in a straight line.

        If the path is never that far away (a tight circle), fall back to the
        point one radius along the path. If the vehicle is already further than
        `radius` from the path, this is the closest point.
        """
        path = self.path
        start = path.index(self.here.s)
        end = path.index(self.here.s + 2 * radius) + 2
        distance = np.hypot(path.x[start:end] - x, path.y[start:end] - y)
        far_enough = distance >= radius
        i = int(far_enough.argmax())  # first True, or 0 if there is none
        if not far_enough[i]:
            return self.ahead(radius)
        if i == 0:
            return path.at(self.here.s)
        fraction = (radius - distance[i - 1]) / (distance[i] - distance[i - 1])
        return path.at(float(path.s[start + i - 1]) + float(fraction) * path.ds)


class Controller(ABC):
    name: ClassVar[str]
    Params: ClassVar[type]
    needs: ClassVar[frozenset[str]] = frozenset()  # any of "kappa", "d"

    def __init__(self, params: Any, model: ModelParams, dt: float) -> None:
        self.p = params
        self.model = model
        self.dt = dt
        self.reset()

    def reset(self) -> None:
        """Clear internal memory (integrators, warm starts). Called before each run."""

    @abstractmethod
    def step(self, estimate: Estimate, preview: PathPreview) -> float:
        """Return the wanted curvature in 1/m. Limits are applied afterwards."""

    def speed_request(self) -> float | None:
        """Wanted speed in m/s, asked after each step. None means the normal speed."""
        return None
