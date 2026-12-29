
import numpy as np
import pytest
from helpers import QUIET

from path_tracking_lab.controllers import CONTROLLERS
from path_tracking_lab.controllers.base import PathPreview
from path_tracking_lab.linear import discretise, error_model, lqr, place_poles
from path_tracking_lab.observers import OBSERVERS
from path_tracking_lab.observers.base import Estimate
from path_tracking_lab.paths import PATHS, Circle, Clothoid, LaneChange, SCurve, Straight
from path_tracking_lab.plant import ModelParams, PlantParams
from path_tracking_lab.projection import Projector
from path_tracking_lab.simulator import RunResult, Scenario, StartParams, TimingParams, run_algorithm
from path_tracking_lab.status import Status

LINE = Straight(200).build()
OFFSET = StartParams(lateral_offset=1.0)


def run(name: str, scenario: Scenario, observer: str = "", **params) -> RunResult:
    cls = CONTROLLERS[name]
    seen_by = OBSERVERS[observer or ("kalman" if cls.needs else "raw")]
    return run_algorithm(scenario, cls, cls.Params(**params), seen_by, seen_by.Params())


@pytest.mark.parametrize("name", CONTROLLERS)
def test_recovers_from_an_offset_and_settles(name):
    result = run(name, Scenario(LINE, start=OFFSET))
    assert result.status is Status.OK
    assert np.abs(result.lateral_error[result.t > 200]).max() < 0.2


@pytest.mark.parametrize("name", CONTROLLERS)
@pytest.mark.parametrize("path", PATHS)
def test_follows_every_path_with_default_settings(name, path):
    if name == "lqr":
        pytest.skip("has no feedforward and runs wide in bends; see test_plain_lqr_runs_wide_in_bends")
    result = run(name, Scenario(PATHS[path]().build()))
    assert result.status is Status.OK
    assert np.abs(result.lateral_error).max() < 0.5


@pytest.mark.parametrize("name", CONTROLLERS)
def test_mirrored_situation_gives_mirrored_answer(name):
    """Catches sign mistakes: left and right must behave the same."""
    results = []
    for side in (1, -1):
        plant = PlantParams(d=side * 0.005)
        scenario = Scenario(LINE, plant, noise=QUIET, start=StartParams(side * 1.0, side * 5.0))
        results.append(run(name, scenario))
    n = min(len(r.t) for r in results)
    np.testing.assert_allclose(results[0].lateral_error[:n], -results[1].lateral_error[:n], atol=1e-6)


# --- Steady offset from the bias --------------------------------------------

INTEGRATING = ["integral_pure_pursuit", "integral_line_of_sight", "pid", "cascade", "lqi", "super_twisting"]


@pytest.mark.parametrize("name", INTEGRATING)
def test_integral_action_removes_the_offset(name):
    # Super-twisting integrates the estimated sliding distance, not the lateral
    # error itself, so it also needs an observer that the bias does not fool.
    result = run(name, Scenario(Straight(300).build(), noise=QUIET), "ekf_bias" if name == "super_twisting" else "")
    assert abs(result.lateral_error[-50:].mean()) < 0.01


@pytest.mark.parametrize("name", [n for n, c in CONTROLLERS.items() if c.needs])
def test_bias_estimate_removes_the_offset(name):
    result = run(name, Scenario(Straight(300).build(), noise=QUIET), "kalman_bias")
    assert abs(result.lateral_error[-50:].mean()) < 0.01


@pytest.mark.parametrize("name", ["pure_pursuit", "stanley", "line_of_sight", "vector_field", "lqr_feedforward"])
def test_without_either_the_offset_stays(name):
    result = run(name, Scenario(LINE, noise=QUIET))
    assert abs(result.lateral_error[-50:].mean()) > 0.04


# --- Behaviour in bends -----------------------------------------------------


@pytest.mark.parametrize("name", [n for n in CONTROLLERS if n != "lqr"])
def test_path_curvature_is_commanded_once(name):
    """Sitting perfectly on a circle, the right command is the path curvature. Twice that is the classic mistake."""
    path = Circle(radius=10).build()
    model = ModelParams()
    point = path.at(20.0)
    here = Projector(path, 20.0).update(point.x, point.y, point.psi)
    cls = CONTROLLERS[name]
    controller = cls(cls.Params(), model, 0.2)
    estimate = Estimate(point.x, point.y, point.psi, model.v, point.kappa, 0.0)
    assert controller.step(estimate, PathPreview(path, here)) == pytest.approx(0.1, abs=2e-3)


def test_plain_lqr_runs_wide_in_bends():
    """Steady state on a circle: u = kappa = path curvature needs -K1 e - K3 kappa = kappa."""
    path = Circle(radius=20, laps=3).build()
    result = run("lqr", Scenario(path, PlantParams(d=0.0), noise=QUIET))
    cls = CONTROLLERS["lqr"]
    controller = cls(cls.Params(), ModelParams(), 0.2)
    controller.design(0.5)
    expected = -(1 + controller.K[2]) / 20 / controller.K[0]
    middle = (result.s > 150) & (result.s < 300)
    assert result.lateral_error[middle].mean() == pytest.approx(expected, rel=0.05)
    assert expected < -0.5


@pytest.mark.parametrize("path", [SCurve, Clothoid, LaneChange])
def test_preview_beats_simple_feedforward_on_its_own_cost(path):
    """Preview LQR is less accurate but cheaper overall, counting steering effort too."""

    def cost(name):
        r = run(name, Scenario(path().build(), PlantParams(d=0.0, Td=0.0), ModelParams(Td=0.0), QUIET))
        Q, R = CONTROLLERS[name].Params().weights()
        states = np.stack([r.lateral_error, r.heading_error, r.kappa - r.kappa_ref])
        return float((np.diag(Q) @ states**2 + R * (r.u - r.kappa_ref) ** 2).sum())

    assert cost("preview_lqr") < 0.95 * cost("lqr_feedforward")


# --- Linear design tools ----------------------------------------------------


def test_pole_placement_puts_poles_where_asked():
    A, B = discretise(*error_model(0.5, 3.0), 0.2)
    wanted = np.array([0.9, 0.95 + 0.02j, 0.95 - 0.02j])
    K = place_poles(A, B, wanted)
    np.testing.assert_allclose(np.sort_complex(np.linalg.eigvals(A - B @ K[None])), np.sort_complex(wanted), atol=1e-6)


def test_lqr_gain_is_optimal():
    """Any other gain must cost more."""
    A, B = discretise(*error_model(0.5, 3.0), 0.2)
    Q, R = np.diag([1.0, 5.0, 10.0]), 50.0
    K, P = lqr(A, B, Q, R)

    def cost(gain):
        x, total = np.array([1.0, 0.1, 0.0]), 0.0
        for _ in range(3000):
            u = -float(gain @ x)
            total += float(x @ Q @ x) + R * u * u
            x = A @ x + B[:, 0] * u
        return total

    best = cost(K)
    assert best == pytest.approx(float(np.array([1, 0.1, 0]) @ P @ np.array([1, 0.1, 0])), rel=1e-6)
    for i in range(3):
        for change in (0.95, 1.05):
            other = K.copy()
            other[i] *= change
            assert cost(other) > best


# --- Speed ------------------------------------------------------------------


def test_regulated_pursuit_slows_down_and_takes_longer():
    path = Circle(radius=8).build()
    fixed, regulated = (run(name, Scenario(path)) for name in ("pure_pursuit", "regulated_pure_pursuit"))
    assert regulated.v.min() == pytest.approx(0.5 * 8 / 15, rel=0.02)
    assert np.abs(np.diff(regulated.v)).max() <= 0.1 * 0.2 + 1e-9
    assert regulated.t[-1] > 1.5 * fixed.t[-1]


def test_time_based_tracking_catches_up_and_path_following_does_not_care():
    timed = run("pure_pursuit", Scenario(LINE, timing=TimingParams(head_start=3.0)))
    assert timed.timing_error[0] == pytest.approx(3.0)
    assert abs(timed.timing_error[-1]) < 0.1
    assert timed.v.max() <= 0.6 + 1e-9
    assert np.isnan(run("pure_pursuit", Scenario(LINE)).timing_error).all()


def test_wrong_speed_model_acts_as_a_speed_sensor_error():
    scenario = Scenario(LINE, model=ModelParams(v=0.6), timing=TimingParams(gain=0.0))
    result = run("pure_pursuit", scenario)
    assert result.v[-1] == pytest.approx(0.5)


# --- Robustness of the plumbing ---------------------------------------------


@pytest.mark.parametrize("name", CONTROLLERS)
def test_resets_completely_between_runs(name):
    from path_tracking_lab.simulator import simulate

    cls = CONTROLLERS[name]
    seen_by = OBSERVERS["ekf_bias"]
    scenario = Scenario(SCurve().build(), start=OFFSET, delay_compensation=True)
    controller = cls(cls.Params(), scenario.model, 0.2)
    observer = seen_by(seen_by.Params(), scenario.model, 0.2)
    first, second = (simulate(scenario, controller, observer) for _ in range(2))
    np.testing.assert_array_equal(first.u, second.u)


@pytest.mark.parametrize("name", CONTROLLERS)
def test_has_a_documentation_page(name):
    from pathlib import Path

    page = Path(__file__).parents[1] / "docs" / "algorithms" / f"{name}.md"
    text = page.read_text(encoding="utf-8")
    for parameter in CONTROLLERS[name].Params.__dataclass_fields__:
        assert f"`{parameter}`" in text, f"{page.name} does not explain {parameter}"
