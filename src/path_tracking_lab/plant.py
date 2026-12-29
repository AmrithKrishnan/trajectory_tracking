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
from typing import NamedTuple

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
    accel_max: float = param(0.1, 0.01, 1.0, "m/s^2", "Largest change of speed. Only matters when speed is controlled")
    v_max_factor: float = param(1.2, 1.0, 2.0, "-", "Top speed as a multiple of v. Only matters when speed is controlled")


@dataclass(frozen=True)
class ModelParams:
    """What the controller side believes. No bias entry: that has to be estimated."""

    v: float = param(0.5, 0.1, 2.0, "m/s", "Assumed speed. If it differs from the plant, the speed reading is wrong by the same ratio")
    tau: float = param(3.0, 0.1, 10.0, "s", "Assumed steering time constant")
    Td: float = param(1.0, 0.0, 5.0, "s", "Assumed dead time")
    u_max: float = param(0.2, 0.02, 1.0, "1/m", "Command limit applied in the control software")
    kappa_rate_max: float = param(0.05, 0.005, 1.0, "1/m/s", "Assumed curvature rate limit")


class Motion(NamedTuple):
    """Where the vehicle is and how it is steering."""

    x: float
    y: float
    psi: float
    kappa: float


def advance(m: Motion, u: float, d: float, v: float, tau: float, kappa_rate_max: float, h: float) -> Motion:
    """One RK4 step of length h. `u` is the command that acts now, dead time already applied."""

    def kappa_dot(kappa: float) -> float:
        return clamp((u + d - kappa) / tau, kappa_rate_max)

    # x and y do not feed back into any derivative, so only psi and kappa need
    # intermediate values.
    a1 = kappa_dot(m.kappa)
    k2 = m.kappa + 0.5 * h * a1
    a2 = kappa_dot(k2)
    k3 = m.kappa + 0.5 * h * a2
    a3 = kappa_dot(k3)
    k4 = m.kappa + h * a3
    a4 = kappa_dot(k4)

    psi1 = m.psi
    psi2 = psi1 + 0.5 * h * v * m.kappa
    psi3 = psi1 + 0.5 * h * v * k2
    psi4 = psi1 + h * v * k3
    return Motion(
        m.x + h * v / 6 * (math.cos(psi1) + 2 * math.cos(psi2) + 2 * math.cos(psi3) + math.cos(psi4)),
        m.y + h * v / 6 * (math.sin(psi1) + 2 * math.sin(psi2) + 2 * math.sin(psi3) + math.sin(psi4)),
        psi1 + h * v / 6 * (m.kappa + 2 * k2 + 2 * k3 + k4),
        m.kappa + h / 6 * (a1 + 2 * a2 + 2 * a3 + a4),
    )


class Plant:
    """The true vehicle, stepped with a fixed dt.

    The dead time is a queue of past commands, so Td is rounded to a whole
    number of integration steps. The queue starts filled with zeros.
    """

    def __init__(self, params: PlantParams, dt: float, x: float, y: float, psi: float, kappa: float) -> None:
        if params.tau <= 0 or params.Td < 0 or dt <= 0:
            raise ValueError("need tau > 0, Td >= 0 and dt > 0")
        self.p = params
        self.dt = dt
        self.motion = Motion(x, y, psi, kappa)
        self.v = params.v
        self.rate_limited = False
        self._pending = deque([0.0] * round(params.Td / dt))

    def step(self, u: float, v_request: float | None = None) -> None:
        """Advance by dt with the command held constant. No speed request means the normal speed."""
        p = self.p
        self._pending.append(clamp(u, p.u_max))
        u_delayed = self._pending.popleft()
        self.rate_limited = abs(u_delayed + p.d - self.motion.kappa) / p.tau > p.kappa_rate_max

        target = p.v if v_request is None else min(max(v_request, 0.0), p.v * p.v_max_factor)
        v_new = self.v + clamp(target - self.v, p.accel_max * self.dt)
        v_mean = (self.v + v_new) / 2
        self.v = v_new
        self.motion = advance(self.motion, u_delayed, p.d, v_mean, p.tau, p.kappa_rate_max, self.dt)
