"""Small linear-control toolbox: models, discretisation, pole placement, LQR.

All models are small-error versions of the plant, with the dead time left out.
Delay compensation (prediction.py) is what makes leaving it out acceptable.
"""

from __future__ import annotations

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from path_tracking_lab.paths import Array


def error_model(v: float, tau: float) -> tuple[Array, Array]:
    """Continuous model of [lateral error, heading error, kappa - path curvature].

        e_dot     = v * psi_e
        psi_e_dot = v * kappa_dev
        kappa_dev_dot = (u_dev - kappa_dev) / tau
    """
    A = np.array([[0.0, v, 0.0], [0.0, 0.0, v], [0.0, 0.0, -1 / tau]])
    B = np.array([[0.0], [0.0], [1 / tau]])
    return A, B


def discretise(A: Array, B: Array, dt: float) -> tuple[Array, Array]:
    """Exact discrete model for an input held constant over dt."""
    n, m = B.shape
    block = np.zeros((n + m, n + m))
    block[:n, :n], block[:n, n:] = A, B
    full = expm(block * dt)
    return full[:n, :n], full[:n, n:]


def place_poles(A: Array, B: Array, poles: Array) -> Array:
    """Gain K such that A - B K has these eigenvalues (Ackermann, single input)."""
    n = len(A)
    controllability = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    wanted = np.real(np.poly(poles))
    polynomial = sum(c * np.linalg.matrix_power(A, n - i) for i, c in enumerate(wanted))
    return np.linalg.solve(controllability.T, np.eye(n)[-1]) @ polynomial


def lqr(A: Array, B: Array, Q: Array, R: float) -> tuple[Array, Array]:
    """Discrete LQR for a single input. Returns gain K and cost matrix P."""
    P = solve_discrete_are(A, B, Q, np.array([[R]]))
    K = (B.T @ P @ A) / (R + float((B.T @ P @ B)[0, 0]))
    return K[0], P
