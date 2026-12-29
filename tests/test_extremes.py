"""Sliders invite extreme values. Bad tuning may lose the path, but must never crash."""

import warnings
from dataclasses import fields

import numpy as np
import pytest

from path_tracking_lab.controllers import CONTROLLERS
from path_tracking_lab.observers import OBSERVERS
from path_tracking_lab.params import specs
from path_tracking_lab.paths import SCurve
from path_tracking_lab.plant import ModelParams, PlantParams
from path_tracking_lab.simulator import Scenario, SimParams, StartParams, run_algorithm

PATH = SCurve(bend_length=20.0, straight=5.0).build()
START = StartParams(lateral_offset=1.0)


def run(controller, observer, controller_params=None, observer_params=None, **scenario):
    c, o = CONTROLLERS[controller], OBSERVERS[observer]
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        result = run_algorithm(
            Scenario(PATH, start=START, **scenario), c, controller_params or c.Params(), o, observer_params or o.Params()
        )
    assert np.isfinite(result.u_wanted).all() and np.isfinite(result.lateral_error).all()


@pytest.mark.parametrize("name", CONTROLLERS)
def test_controller_sliders(name):
    params = CONTROLLERS[name].Params
    for spec in specs(params):
        for value in (spec.low, spec.high):
            run(name, "kalman_bias", params(**{spec.name: value}))


@pytest.mark.parametrize("name", OBSERVERS)
def test_observer_sliders(name):
    params = OBSERVERS[name].Params
    for spec in specs(params):
        for value in (spec.low, spec.high):
            run("pure_pursuit" if name == "raw" else "lqi", name, observer_params=params(**{spec.name: value}))


@pytest.mark.parametrize("field", [f.name for f in fields(ModelParams)])
@pytest.mark.parametrize("observer", ["luenberger_bias", "kalman_bias", "ekf_bias"])
def test_model_and_plant_sliders(field, observer):
    spec = next(s for s in specs(ModelParams) if s.name == field)
    for value in (spec.low, spec.high):
        for controller in ("preview_lqr", "pole_placement", "feedback_linearisation"):
            run(controller, observer, model=ModelParams(**{field: value}), delay_compensation=True)
            run(controller, observer, model=ModelParams(**{field: value}), plant=PlantParams(**{field: value}))


@pytest.mark.parametrize("period", [0.05, 0.13, 2.0])
@pytest.mark.parametrize("name", CONTROLLERS)
def test_control_period(name, period):
    run(name, "ekf_bias", sim=SimParams(control_period=period), delay_compensation=True)
