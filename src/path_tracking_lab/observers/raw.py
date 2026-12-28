"""No observer: pass the noisy measurements straight through."""

from __future__ import annotations

from dataclasses import dataclass

from path_tracking_lab.observers.base import Estimate, Measurement, Observer


@dataclass(frozen=True)
class RawParams:
    """Nothing to tune."""


class RawMeasurements(Observer):
    name = "raw"
    Params = RawParams

    def reset(self) -> None:
        pass

    def step(self, measurement: Measurement, u_applied: float) -> Estimate:
        return Estimate(*measurement, v=self.model.v)
