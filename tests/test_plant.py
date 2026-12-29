import math
from dataclasses import replace

import pytest
from helpers import LAG_ONLY

from path_tracking_lab.plant import Plant, PlantParams

DT = 0.05


def test_step_response_matches_first_order_lag():
    plant = Plant(LAG_ONLY, DT, 0, 0, 0, 0)
    u, v, tau = 0.1, LAG_ONLY.v, LAG_ONLY.tau
    for k in range(1, 401):
        plant.step(u)
        t = k * DT
        assert plant.motion.kappa == pytest.approx(u * (1 - math.exp(-t / tau)), abs=1e-8)
        assert plant.motion.psi == pytest.approx(v * u * (t - tau * (1 - math.exp(-t / tau))), abs=1e-8)


def test_constant_curvature_drives_a_circle():
    plant = Plant(LAG_ONLY, DT, 0, 0, 0, 0.1)
    for _ in range(400):
        plant.step(0.1)
        assert math.hypot(plant.motion.x, plant.motion.y - 10) == pytest.approx(10, abs=1e-6)


def test_dead_time_delays_the_response_exactly():
    delayed = Plant(replace(LAG_ONLY, Td=1.0), DT, 0, 0, 0, 0)
    prompt = Plant(LAG_ONLY, DT, 0, 0, 0, 0)
    for _ in range(20):
        delayed.step(0.1)
        assert delayed.motion.kappa == 0
    for _ in range(50):
        delayed.step(0.1)
        prompt.step(0.1)
        assert delayed.motion.kappa == pytest.approx(prompt.motion.kappa)


def test_limits_and_bias():
    p = PlantParams()
    plant = Plant(p, DT, 0, 0, 0, -0.2)
    for _ in range(2000):
        before = plant.motion.kappa
        plant.step(5.0)
        assert abs(plant.motion.kappa - before) <= p.kappa_rate_max * DT + 1e-12
    # The bias is added after the command limit, so it can exceed u_max.
    assert plant.motion.kappa == pytest.approx(p.u_max + p.d)
