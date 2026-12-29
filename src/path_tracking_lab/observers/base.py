"""Common observer interface: measurements in, state estimate out."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, ClassVar, NamedTuple

from path_tracking_lab.plant import ModelParams


class Measurement(NamedTuple):
    x: float
    y: float
    psi: float
    v: float  # speed reading


@dataclass(frozen=True)
class Estimate:
    """What the controller is allowed to know.

    `None` means "this observer cannot tell", which is different from zero.
    """

    x: float
    y: float
    psi: float
    v: float
    kappa: float | None = None
    d: float | None = None
    lead: float = 0.0  # s, how far this state lies in the future (delay compensation)


class Observer(ABC):
    name: ClassVar[str]
    Params: ClassVar[type]
    provides: ClassVar[frozenset[str]] = frozenset()  # any of "kappa", "d"

    def __init__(self, params: Any, model: ModelParams, dt: float) -> None:
        self.p = params
        self.model = model
        self.dt = dt
        self.reset()

    @abstractmethod
    def reset(self) -> None:
        """Forget everything. Called before each run."""

    @abstractmethod
    def step(self, measurement: Measurement, u_applied: float) -> Estimate:
        """Update the estimate.

        `u_applied` is the clamped command sent during the interval that just
        ended (0 on the first call), not the controller's unclamped wish.
        """
