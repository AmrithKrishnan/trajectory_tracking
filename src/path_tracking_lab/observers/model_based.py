"""Luenberger observer, Kalman filter and extended Kalman filter.

All three work the same way each step:
    1. predict: drive a copy of the vehicle model with the commands that acted
    2. correct: shift the prediction towards the measurement by gain * mismatch
They differ only in where the gain comes from.

Heading, curvature and bias form an exactly linear system driven by u, and
heading is measured. So the first two estimate those three from heading alone
and filter position separately. The EKF treats all states together, which also
lets position measurements correct the heading and curvature.

The `_bias` versions also estimate the curvature bias d.
"""

from __future__ import annotations

import math
from abc import abstractmethod
from dataclasses import dataclass
from typing import ClassVar

import numpy as np
from scipy.linalg import solve_discrete_are

from path_tracking_lab.linear import discretise, place_poles
from path_tracking_lab.observers.base import Estimate, Measurement, Observer
from path_tracking_lab.params import param
from path_tracking_lab.paths import Array
from path_tracking_lab.plant import Motion
from path_tracking_lab.prediction import CommandHistory, roll_forward
from path_tracking_lab.projection import wrap_angle


class ModelObserver(Observer):
    """Shared predict step. Starts at the first measurement with kappa = d = 0."""

    estimates_bias: ClassVar[bool] = False
    provides = frozenset({"kappa"})

    def reset(self) -> None:
        self.history = CommandHistory(self.model.Td, self.dt)
        self.motion: Motion | None = None
        self.d = 0.0
        self.prepare()

    @abstractmethod
    def prepare(self) -> None:
        """Compute gains. Called at reset."""

    @abstractmethod
    def correct(self, predicted: Motion, measurement: Measurement) -> Motion:
        """Return the corrected state, and update self.d if the bias is estimated."""

    def step(self, measurement: Measurement, u_applied: float) -> Estimate:
        if self.motion is None:
            self.motion = Motion(measurement.x, measurement.y, measurement.psi, 0.0)
        else:
            self.history.push(u_applied)
            predicted = roll_forward(self.motion, self.history.acted_last_period(), self.d, measurement.v, self.model)
            self.motion = self.correct(predicted, measurement)
        return Estimate(*self.motion[:3], v=measurement.v, kappa=self.motion.kappa,
                        d=self.d if self.estimates_bias else None)  # fmt: skip


class FixedGainObserver(ModelObserver):
    """Constant gains, computed once."""

    gains: list[float]  # correction of psi, kappa (and d) per radian of heading mismatch
    position_gain: float

    def heading_model(self) -> tuple[Array, Array]:
        """Discrete model of [psi, kappa] or [psi, kappa, d], and the heading output row."""
        v, tau = self.model.v, self.model.tau
        A = np.array([[0, v, 0], [0, -1 / tau, 1 / tau], [0, 0, 0]])
        n = 3 if self.estimates_bias else 2
        Ad, _ = discretise(A[:n, :n], np.zeros((n, 1)), self.dt)
        return Ad, np.eye(n)[:1]

    def correct(self, predicted: Motion, measurement: Measurement) -> Motion:
        mismatch = wrap_angle(measurement.psi - predicted.psi)
        if self.estimates_bias:
            self.d += self.gains[2] * mismatch
        return Motion(
            predicted.x + self.position_gain * (measurement.x - predicted.x),
            predicted.y + self.position_gain * (measurement.y - predicted.y),
            predicted.psi + self.gains[0] * mismatch,
            predicted.kappa + self.gains[1] * mismatch,
        )


@dataclass(frozen=True)
class LuenbergerParams:
    speed: float = param(0.5, 0.05, 5.0, "1/s", "How fast heading and curvature errors die out. Faster lets more noise in")
    position_speed: float = param(0.5, 0.05, 5.0, "1/s", "How fast position errors die out")


@dataclass(frozen=True)
class LuenbergerBiasParams(LuenbergerParams):
    bias_speed: float = param(0.15, 0.01, 2.0, "1/s", "How fast the bias estimate converges")


class Luenberger(FixedGainObserver):
    """You choose how fast each error dies out; pole placement finds the gain."""

    name = "luenberger"
    Params = LuenbergerParams

    def prepare(self) -> None:
        A, C = self.heading_model()
        # Slightly different speeds, because equal poles amplify noise.
        speeds = [self.p.speed, 1.3 * self.p.speed]
        if self.estimates_bias:
            speeds.append(self.p.bias_speed)
        poles = np.exp(-np.array(speeds) * self.dt)
        # The error after a correction follows (A - gain * C A).
        self.gains = place_poles(A.T, (C @ A).T, poles).tolist()
        self.position_gain = 1 - math.exp(-self.p.position_speed * self.dt)


class LuenbergerBias(Luenberger):
    name = "luenberger_bias"
    Params = LuenbergerBiasParams
    estimates_bias = True
    provides = frozenset({"kappa", "d"})


@dataclass(frozen=True)
class KalmanParams:
    sigma_xy: float = param(0.02, 0.001, 0.5, "m", "Assumed position noise")
    sigma_psi_deg: float = param(0.5, 0.01, 10.0, "deg", "Assumed heading noise")
    drift_xy: float = param(0.01, 0.001, 0.2, "m/sqrt(s)", "Distrust in predicted position. Higher follows measurements more")
    drift_psi_deg: float = param(0.1, 0.01, 5.0, "deg/sqrt(s)", "Distrust in predicted heading")
    drift_kappa: float = param(0.002, 0.0001, 0.05, "1/m/sqrt(s)", "Distrust in predicted curvature")


@dataclass(frozen=True)
class KalmanBiasParams(KalmanParams):
    drift_d: float = param(0.0002, 0.00001, 0.01, "1/m/sqrt(s)", "How quickly the bias may wander. Higher converges faster but noisier")


class Kalman(FixedGainObserver):
    """You describe how noisy things are; the best constant gain follows from that."""

    name = "kalman"
    Params = KalmanParams

    def prepare(self) -> None:
        p = self.p
        A, C = self.heading_model()
        drift = [math.radians(p.drift_psi_deg), p.drift_kappa]
        if self.estimates_bias:
            drift.append(p.drift_d)
        self.gains = self._gain(A, C, drift, math.radians(p.sigma_psi_deg))
        self.position_gain = self._gain(np.eye(1), np.eye(1), [p.drift_xy], p.sigma_xy)[0]

    def _gain(self, A: Array, C: Array, drift: list[float], sigma: float) -> list[float]:
        P = solve_discrete_are(A.T, C.T, np.diag(np.square(drift)) * self.dt, np.array([[sigma**2]]))
        return (P @ C.T / (C @ P @ C.T + sigma**2))[:, 0].tolist()


class KalmanBias(Kalman):
    name = "kalman_bias"
    Params = KalmanBiasParams
    estimates_bias = True
    provides = frozenset({"kappa", "d"})


class ExtendedKalman(ModelObserver):
    """Tracks its own uncertainty and recomputes the gain every step."""

    name = "ekf"
    Params = KalmanParams

    def prepare(self) -> None:
        p = self.p
        drift = [p.drift_xy, p.drift_xy, math.radians(p.drift_psi_deg), p.drift_kappa]
        sigma = [p.sigma_xy, p.sigma_xy, math.radians(p.sigma_psi_deg)]
        # Initial doubt: as good as one measurement, curvature and bias unknown.
        doubt = [*sigma, 0.05]
        if self.estimates_bias:
            drift.append(p.drift_d)
            doubt.append(0.01)
        self.Q = np.diag(np.square(drift)) * self.dt
        self.R = np.diag(np.square(sigma))
        self.P = np.diag(np.square(doubt))

    def _jacobian(self, psi: float, v: float) -> Array:
        """How a small change in each state carries over to the next step."""
        n, h, tau = len(self.P), self.dt, self.model.tau
        decay = math.exp(-h / tau)
        turned = tau * (1 - decay)  # integral of a decaying kappa over one step
        F = np.eye(n)
        F[0, 2], F[1, 2] = -v * h * math.sin(psi), v * h * math.cos(psi)
        F[2, 3] = v * turned
        F[0, 3], F[1, 3] = F[0, 2] * v * h / 2, F[1, 2] * v * h / 2
        F[3, 3] = decay
        if self.estimates_bias:
            F[2, 4], F[3, 4] = v * (h - turned), 1 - decay
        return F

    def correct(self, predicted: Motion, measurement: Measurement) -> Motion:
        F = self._jacobian(predicted.psi, measurement.v)
        P = F @ self.P @ F.T + self.Q
        K = np.linalg.solve(P[:3, :3] + self.R, P[:3]).T
        self.P = P - K @ P[:3]
        self.P = (self.P + self.P.T) / 2  # keep rounding from breaking symmetry
        mismatch = np.array([
            measurement.x - predicted.x, measurement.y - predicted.y, wrap_angle(measurement.psi - predicted.psi)
        ])  # fmt: skip
        shift = (K @ mismatch).tolist()
        if self.estimates_bias:
            self.d += shift[4]
        return Motion(*(a + b for a, b in zip(predicted, shift)))


class ExtendedKalmanBias(ExtendedKalman):
    name = "ekf_bias"
    Params = KalmanBiasParams
    estimates_bias = True
    provides = frozenset({"kappa", "d"})
