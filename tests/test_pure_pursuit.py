from dataclasses import replace

import numpy as np
import pytest
from helpers import LAG_ONLY, QUIET, drive

from path_tracking_lab.paths import Circle, Straight
from path_tracking_lab.plant import ModelParams, PlantParams
from path_tracking_lab.simulator import Scenario, SimParams, StartParams
from path_tracking_lab.status import Status

FAST = SimParams(dt=0.05, control_period=0.05)


@pytest.mark.parametrize("lookahead", [4.0, 5.0, 6.0])
@pytest.mark.parametrize("d", [0.005, -0.003])
def test_bias_causes_the_predicted_offset(lookahead, d):
    run = drive(Scenario(Straight(length=200).build(), plant=PlantParams(d=d), noise=QUIET), lookahead)
    assert run.lateral_error[-1] == pytest.approx(d * lookahead**2 / 2, rel=0.02)


def growth(plant: PlantParams, sim: SimParams, lookahead: float) -> float:
    """Late swing divided by early swing. Above 1 means unstable."""
    scenario = Scenario(
        Straight(length=100).build(), plant, ModelParams(v=plant.v, u_max=1e6), QUIET, StartParams(0.001), sim
    )
    e = drive(scenario, lookahead).lateral_error
    quarter = len(e) // 4
    return float(np.ptp(e[-quarter:]) / np.ptp(e[:quarter]))


@pytest.mark.parametrize(("v", "tau"), [(0.5, 3.0), (0.5, 2.0), (1.0, 1.5)])
def test_stable_only_above_v_tau_without_delay(v, tau):
    plant = replace(LAG_ONLY, v=v, tau=tau)
    assert growth(plant, FAST, 1.15 * v * tau) < 0.7
    assert growth(plant, FAST, 0.85 * v * tau) > 1.5


def test_delay_raises_the_stability_limit():
    """With Td = 1 s and 0.2 s control period, theory puts the limit at 2.94 m."""
    plant = replace(LAG_ONLY, Td=1.0)
    assert growth(plant, SimParams(), 2.7) > 1.2
    assert growth(plant, SimParams(), 3.2) < 0.8


def test_perfect_circle_when_nothing_disturbs_it():
    scenario = Scenario(Circle().build(), LAG_ONLY, noise=QUIET, start=StartParams(kappa=0.1), sim=FAST)
    # Goal points in the final lookahead distance lie on the straight tail.
    run = drive(scenario, 4.0)
    assert np.abs(run.lateral_error[run.s < run.scenario.path.length - 4.5]).max() < 1e-3


@pytest.mark.parametrize(
    ("offset", "rate_limit", "status"),
    [(0.5, 0.05, Status.OK), (1.0, 0.05, Status.DIVERGED), (1.0, 1e6, Status.OK)],
)
def test_rate_limit_destabilises_large_errors_only(offset, rate_limit, status):
    """Ld = 2 m is above v * tau = 1.5 m, so the linear rule alone says stable."""
    plant = PlantParams(Td=0.0, kappa_rate_max=rate_limit)
    path = Straight(length=200).build()
    assert drive(Scenario(path, plant, noise=QUIET, start=StartParams(offset)), 2.0).status is status
