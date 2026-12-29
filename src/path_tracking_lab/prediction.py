"""Dead time: remembering past commands and predicting past their delay."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import replace

from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.plant import ModelParams, Motion, advance

Segment = tuple[float, float]  # (command, seconds it lasts)


class CommandHistory:
    """Knows which past command is acting on the steering at any moment.

    With Td = n periods + a remainder, the command acting now was sent n or
    n + 1 periods ago, and it can change part-way through a period.
    """

    def __init__(self, Td: float, period: float) -> None:
        self.period = period
        self.whole = math.floor(Td / period + 1e-9)
        self.rest = max(Td - self.whole * period, 0.0)
        self._commands = deque([0.0] * (self.whole + 2), maxlen=self.whole + 2)

    def push(self, u: float) -> None:
        """Record the command that was held during the period that just ended."""
        self._commands.append(u)

    def acted_last_period(self) -> list[Segment]:
        """Commands that reached the steering during the period that just ended."""
        return _drop_empty([(self._commands[0], self.rest), (self._commands[1], self.period - self.rest)])

    def still_to_act(self) -> list[Segment]:
        """Commands already sent that will act during the next Td seconds."""
        newer = list(self._commands)[2:]
        return _drop_empty([(self._commands[1], self.rest), *((u, self.period) for u in newer)])


def _drop_empty(segments: list[Segment]) -> list[Segment]:
    return [(u, h) for u, h in segments if h > 1e-9]


def roll_forward(m: Motion, segments: list[Segment], d: float, v: float, model: ModelParams) -> Motion:
    """Drive the controller's model through a list of commands."""
    longest = min(0.25, 0.5 * model.tau)  # keeps RK4 accurate and stable
    for u, duration in segments:
        steps = math.ceil(duration / longest)
        for _ in range(steps):
            m = advance(m, u, d, v, model.tau, model.kappa_rate_max, duration / steps)
    return m


class DelayPredictor:
    """Delay compensation that works with any controller.

    A command sent now acts Td seconds from now. So the controller is shown the
    state the vehicle will have then, which is predictable because all commands
    acting until then have already been sent.

    If the observer gives no kappa, the predictor uses its own guess: the
    steering lag driven by past commands. That guess misses the bias d.
    """

    def __init__(self, model: ModelParams, period: float) -> None:
        self.model = model
        self.history = CommandHistory(model.Td, period)
        self._kappa_guess = 0.0
        self._first = True

    def step(self, estimate: Estimate, u_applied: float) -> Estimate:
        if not self._first:
            self.history.push(u_applied)
            guess = Motion(0.0, 0.0, 0.0, self._kappa_guess)
            self._kappa_guess = roll_forward(guess, self.history.acted_last_period(), 0.0, 0.0, self.model).kappa
        self._first = False

        kappa = self._kappa_guess if estimate.kappa is None else estimate.kappa
        now = Motion(estimate.x, estimate.y, estimate.psi, kappa)
        then = roll_forward(now, self.history.still_to_act(), estimate.d or 0.0, estimate.v, self.model)
        return replace(
            estimate, x=then.x, y=then.y, psi=then.psi, lead=self.model.Td,
            kappa=None if estimate.kappa is None else then.kappa,
        )  # fmt: skip
