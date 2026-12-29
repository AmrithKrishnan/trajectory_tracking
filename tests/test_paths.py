import math

import numpy as np
import pytest

from path_tracking_lab.params import specs
from path_tracking_lab.paths import PATHS, TAIL, Circle, FigureEight, feasibility, spline_path
from path_tracking_lab.plant import PlantParams
from path_tracking_lab.projection import Projector


def test_circle_curvature_and_shape():
    path = Circle(radius=8.0).build()
    assert path.length == pytest.approx(2 * math.pi * 8)
    for s in np.linspace(0, path.length, 50):
        point = path.at(s)
        assert point.kappa == pytest.approx(1 / 8)
        assert point.psi == pytest.approx(s / 8, abs=1e-6)
        assert math.hypot(point.x, point.y - 8) == pytest.approx(8, abs=1e-4)


@pytest.mark.parametrize("name", PATHS)
def test_heading_curvature_and_spacing_agree_with_position(name):
    """Differentiate the positions numerically and compare with the table."""
    path = PATHS[name]().build()
    on = path.on_path
    x, y, psi, kappa = path.x[on], path.y[on], path.psi[on], path.kappa[on]
    assert np.hypot(np.diff(x), np.diff(y)) == pytest.approx(path.ds, rel=1e-4)
    chord_heading = np.arctan2(np.diff(y), np.diff(x))
    error = chord_heading - (psi[1:] + psi[:-1]) / 2
    assert np.abs(np.arctan2(np.sin(error), np.cos(error))).max() < 1e-4
    assert np.gradient(psi, path.ds)[1:-1] == pytest.approx(kappa[1:-1], abs=1e-3)


@pytest.mark.parametrize("name", PATHS)
def test_default_paths_are_drivable(name):
    p = PlantParams()
    check = feasibility(PATHS[name]().build(), p.v, p.tau, p.u_max, p.kappa_rate_max, p.d)
    assert check.feasible
    assert check.peak_curvature <= 0.1201


def test_path_continues_straight_past_both_ends():
    path = Circle().build()
    end = path.at(path.length)
    beyond = path.at(path.length + 5)
    assert beyond.kappa == 0
    assert (beyond.x, beyond.y) == pytest.approx((end.x + 5 * math.cos(end.psi), end.y + 5 * math.sin(end.psi)))
    assert path.at(-TAIL / 2).x == pytest.approx(-TAIL / 2)


def test_spline_passes_through_waypoints():
    waypoints = [(0, 0), (10, 5), (20, 0), (35, 5)]
    path = spline_path(waypoints)
    for x, y in waypoints:
        assert np.hypot(path.x - x, path.y - y).min() < path.ds
    with pytest.raises(ValueError, match="identical"):
        spline_path([(0, 0), (0, 0), (1, 1)])


def test_projection_signs():
    path = Circle(radius=10).build()
    point = path.at(5.0)
    x = point.x - 0.5 * math.sin(point.psi)
    y = point.y + 0.5 * math.cos(point.psi)
    result = Projector(path, s_start=4.5).update(x, y, point.psi + 0.1 + 2 * math.pi)
    assert result.s == pytest.approx(5.0, abs=1e-3)
    assert result.lateral_error == pytest.approx(0.5, abs=1e-4)
    assert result.heading_error == pytest.approx(0.1, abs=1e-3)


@pytest.mark.parametrize("offset", [-0.8, 0.0, 0.8])
def test_projection_does_not_jump_branches_on_figure_eight(offset):
    path = FigureEight(laps=2).build()
    projector = Projector(path)
    for s in np.arange(0, path.length, 0.1):
        p = path.at(s)
        result = projector.update(p.x - offset * math.sin(p.psi), p.y + offset * math.cos(p.psi), p.psi)
        assert result.s == pytest.approx(s, abs=0.01)
        assert result.lateral_error == pytest.approx(offset, abs=0.01)


def test_every_slider_is_fully_described():
    assert [s.name for s in specs(Circle)] == ["radius", "laps"]
    for cls in PATHS.values():
        for spec in specs(cls):
            assert spec.low <= spec.default <= spec.high and spec.description


def test_every_slider_can_reach_its_default():
    from path_tracking_lab.controllers import CONTROLLERS
    from path_tracking_lab.metrics import MetricParams
    from path_tracking_lab.plant import ModelParams
    from path_tracking_lab.simulator import NoiseParams, SimParams, StartParams

    groups = [PlantParams, ModelParams, NoiseParams, StartParams, SimParams, MetricParams, *PATHS.values()]
    for params in [*groups, *(c.Params for c in CONTROLLERS.values())]:
        for spec in specs(params):
            positions = (spec.default - spec.low) / spec.step
            assert positions == pytest.approx(round(positions), abs=1e-6), spec.name
            assert round(spec.step, spec.decimals) == spec.step, spec.name
