"""The true vehicle: a unicycle whose curvature follows the command slowly.

    x_dot     = v cos(psi)
    y_dot     = v sin(psi)
    psi_dot   = v kappa
    kappa_dot = (sat(u(t - Td)) + d - kappa) / tau,   then rate limited

There are two parameter sets on purpose. `PlantParams` is the truth and is only
seen by the simulator. `ModelParams` is what controllers and observers believe.
Making them different is how model mismatch is studied.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from path_tracking_lab.params import param


def clamp(value: float, limit: float) -> float:
    """Limit `value` to the range [-limit, +limit]."""
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class PlantParams:
    """The truth. Controllers must never read this."""

    v: float = param(0.5, 0.1, 2.0, "m/s", "True forward speed")
    tau: float = param(3.0, 0.1, 10.0, "s", "True steering time constant")
    Td: float = param(1.0, 0.0, 5.0, "s", "True dead time between command and steering response")
    u_max: float = param(0.2, 0.02, 1.0, "1/m", "True limit on commanded curvature")
    kappa_rate_max: float = param(0.05, 0.005, 1.0, "1/m/s", "True limit on how fast curvature can change")
    d: float = param(0.005, -0.05, 0.05, "1/m", "Constant curvature bias, e.g. a misaligned wheel")


@dataclass(frozen=True)
class ModelParams:
    """What the controller side believes. No bias entry: that has to be estimated."""

    v: float = param(0.5, 0.1, 2.0, "m/s", "Assumed forward speed")
    tau: float = param(3.0, 0.1, 10.0, "s", "Assumed steering time constant")
    Td: float = param(1.0, 0.0, 5.0, "s", "Assumed dead time")
    u_max: float = param(0.2, 0.02, 1.0, "1/m", "Command limit applied in the control software")
    kappa_rate_max: float = param(0.05, 0.005, 1.0, "1/m/s", "Assumed curvature rate limit")


class Plant:
    """Integrates the vehicle with fixed-step RK4.

    The dead time is a queue of past commands, so Td is rounded to a whole
    number of integration steps. The queue starts filled with zeros.
    """

    def __init__(self, params: PlantParams, dt: float, x: float, y: float, psi: float, kappa: float) -> None:
        if params.tau <= 0 or params.Td < 0 or dt <= 0:
            raise ValueError("need tau > 0, Td >= 0 and dt > 0")
        self.p = params
        self.dt = dt
        self.x, self.y, self.psi, self.kappa = x, y, psi, kappa
        self.rate_limited = False
        self._pending = deque([0.0] * round(params.Td / dt))

    def _kappa_dot(self, kappa: float, u_delayed: float) -> float:
        wanted = (u_delayed + self.p.d - kappa) / self.p.tau
        return clamp(wanted, self.p.kappa_rate_max)

    def step(self, u: float) -> None:
        """Advance by dt with the command `u` held constant."""
        self._pending.append(clamp(u, self.p.u_max))
        u_delayed = self._pending.popleft()

        h, v = self.dt, self.p.v
        psi, kappa = self.psi, self.kappa
        self.rate_limited = abs(u_delayed + self.p.d - kappa) / self.p.tau > self.p.kappa_rate_max

        # RK4. x and y do not feed back into any derivative, so only psi and
        # kappa need intermediate values.
        a1 = self._kappa_dot(kappa, u_delayed)
        k2 = kappa + 0.5 * h * a1
        a2 = self._kappa_dot(k2, u_delayed)
        k3 = kappa + 0.5 * h * a2
        a3 = self._kappa_dot(k3, u_delayed)
        k4 = kappa + h * a3
        a4 = self._kappa_dot(k4, u_delayed)

        psi2 = psi + 0.5 * h * v * kappa
        psi3 = psi + 0.5 * h * v * k2
        psi4 = psi + h * v * k3

        self.x += h * v / 6 * (math.cos(psi) + 2 * math.cos(psi2) + 2 * math.cos(psi3) + math.cos(psi4))
        self.y += h * v / 6 * (math.sin(psi) + 2 * math.sin(psi2) + 2 * math.sin(psi3) + math.sin(psi4))
        self.psi += h * v / 6 * (kappa + 2 * k2 + 2 * k3 + k4)
        self.kappa += h / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
