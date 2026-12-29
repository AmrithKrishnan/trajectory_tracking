import math
from dataclasses import replace

import numpy as np
import pytest
from helpers import QUIET

from path_tracking_lab.controllers.pure_pursuit import PurePursuit, PurePursuitParams
from path_tracking_lab.observers import OBSERVERS
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.paths import FigureEight, SCurve, Straight
from path_tracking_lab.plant import ModelParams, Plant, PlantParams
from path_tracking_lab.prediction import DelayPredictor
from path_tracking_lab.simulator import Scenario, StartParams, run_algorithm

MODEL_BASED = [name for name in OBSERVERS if name != "raw"]
WITH_BIAS = [name for name in OBSERVERS if name.endswith("_bias")]


def run(observer, scenario):
    cls = OBSERVERS[observer]
    return run_algorithm(scenario, PurePursuit, PurePursuitParams(), cls, cls.Params())


@pytest.mark.parametrize("observer", MODEL_BASED)
def test_converges_to_the_truth_without_noise_or_bias(observer):
    """Starts with the wrong curvature and has to find the right one."""
    scenario = Scenario(SCurve().build(), PlantParams(d=0.0), noise=QUIET, start=StartParams(kappa=0.05))
    result = run(observer, scenario)
    late = result.t > 60
    assert np.abs(result.kappa_est - result.kappa)[late].max() < 1e-3
    assert np.abs(result.psi_est - result.psi)[late].max() < 1e-3
    assert np.hypot(result.x_est - result.x, result.y_est - result.y)[late].max() < 1e-3


@pytest.mark.parametrize("observer", WITH_BIAS)
@pytest.mark.parametrize("d", [0.005, -0.01])
def test_finds_the_bias(observer, d):
    clean = run(observer, Scenario(Straight(150).build(), PlantParams(d=d), noise=QUIET))
    assert clean.d_est[-1] == pytest.approx(d, abs=2e-4)
    noisy = run(observer, Scenario(Straight(150).build(), PlantParams(d=d)))
    assert noisy.d_est[noisy.t > 150].mean() == pytest.approx(d, abs=1.5e-3)


@pytest.mark.parametrize("observer", MODEL_BASED)
def test_filters_noise(observer):
    result = run(observer, Scenario(FigureEight().build()))
    late = result.t > 40
    raw_psi = math.radians(result.scenario.noise.sigma_psi_deg)
    assert np.std((result.psi_est - result.psi)[late]) < 0.7 * raw_psi
    assert np.std((result.x_est - result.x)[late]) < 0.8 * result.scenario.noise.sigma_xy


@pytest.mark.parametrize("Td", [0.0, 0.1, 1.0, 1.35])
def test_prediction_matches_the_plant_when_the_model_is_exact(Td):
    """Predict Td ahead, let the plant drive there, and compare. Includes rate limiting."""
    period, dt = 0.2, 0.05
    params = PlantParams(Td=Td)
    plant = Plant(params, dt, 0, 0, 0.3, 0.02)
    predictor = DelayPredictor(ModelParams(Td=Td), period)
    rng = np.random.default_rng(1)
    predictions, u = [], 0.0
    truth = []
    for k in range(200):
        m = plant.motion
        predictions.append(predictor.step(Estimate(m.x, m.y, m.psi, params.v, m.kappa, params.d), u))
        u = float(rng.uniform(-0.2, 0.2))
        for _ in range(4):
            truth.append(plant.motion)
            plant.step(u)
    shift = round(Td / dt)
    for k, p in enumerate(predictions[:180]):
        assert (p.x, p.y, p.psi, p.kappa) == pytest.approx(tuple(truth[4 * k + shift]), abs=1e-4)


def test_delay_compensation_stabilises_a_short_lookahead():
    """2.6 m weaves out of control with 1 s of delay, but is fine without delay."""
    scenario = Scenario(Straight(120).build(), start=StartParams(0.5))
    cls = OBSERVERS["kalman"]
    for observer, params in ((cls, cls.Params()), (OBSERVERS["raw"], OBSERVERS["raw"].Params())):
        plain = run_algorithm(scenario, PurePursuit, PurePursuitParams(2.6), observer, params)
        helped = run_algorithm(replace(scenario, delay_compensation=True), PurePursuit, PurePursuitParams(2.6), observer, params)
        assert plain.status.value != "ok"
        assert helped.status.value == "ok"
