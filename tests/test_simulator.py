import math

import numpy as np
import pytest
from helpers import QUIET, drive

from path_tracking_lab.controllers.pure_pursuit import PurePursuit, PurePursuitParams
from path_tracking_lab.metrics import compute_metrics
from path_tracking_lab.observers.raw import RawMeasurements, RawParams
from path_tracking_lab.paths import Circle, Clothoid, SCurve, Straight
from path_tracking_lab.plotting import PlottedRun, plot_runs
from path_tracking_lab.simulator import NoiseParams, Scenario, SimParams, StartParams, simulate
from path_tracking_lab.status import Status

LINE = Straight().build()
OFFSET = StartParams(lateral_offset=1.0)


def test_same_seed_same_result():
    runs = [drive(Scenario(LINE, noise=NoiseParams(seed=s), start=OFFSET), 5.0) for s in (7, 7, 8)]
    for name in ("t", "x", "y", "psi", "kappa", "u", "x_est", "psi_est"):
        np.testing.assert_array_equal(getattr(runs[0], name), getattr(runs[1], name))
    assert not np.array_equal(runs[0].u, runs[2].u)


def test_noise_does_not_depend_on_the_controller():
    a, b = (drive(Scenario(LINE), lookahead) for lookahead in (4.0, 6.0))
    n = min(len(a.t), len(b.t))
    np.testing.assert_allclose((a.x_est - a.x)[:n], (b.x_est - b.x)[:n], atol=1e-12)


def test_command_is_clamped_to_the_software_limit():
    run = drive(Scenario(LINE, start=StartParams(lateral_offset=3.0)), 3.0)
    assert np.abs(run.u).max() == run.scenario.model.u_max
    assert np.abs(run.u_wanted).max() > run.scenario.model.u_max


def test_unstable_runs_are_never_reported_as_ok():
    assert drive(Scenario(LINE, start=OFFSET), 2.0).status is Status.DIVERGED
    assert drive(Scenario(LINE, start=OFFSET), 3.0).status is Status.OSCILLATING
    # Too short for a long weave to develop, but clearly out of control.
    assert drive(Scenario(SCurve().build()), 2.0).status is not Status.OK


def test_good_run_on_bends_is_not_mistaken_for_weaving():
    for path in (LINE, SCurve().build(), Circle().build()):
        assert drive(Scenario(path, start=OFFSET), 5.0).status is Status.OK


def test_missing_the_end_and_running_out_of_time_are_reported():
    far = StartParams(lateral_offset=4.0)
    assert drive(Scenario(Straight(length=5).build(), start=far), 20.0).status is Status.OFF_PATH
    backwards = StartParams(heading_offset_deg=180.0)
    assert drive(Scenario(LINE, noise=QUIET, start=backwards), 5.0).status in (Status.TIMEOUT, Status.DIVERGED)


def test_non_finite_command_is_a_failed_run():
    class Broken(PurePursuit):
        def step(self, estimate, preview):
            return math.nan

    sc = Scenario(LINE)
    run = simulate(sc, Broken(PurePursuitParams(), sc.model, 0.2), RawMeasurements(RawParams(), sc.model, 0.2))
    assert run.status is Status.DIVERGED
    assert compute_metrics(run).status == "diverged"


def test_missing_estimate_is_refused():
    class NeedsKappa(PurePursuit):
        needs = frozenset({"kappa"})

    sc = Scenario(LINE)
    with pytest.raises(ValueError, match="kappa"):
        simulate(sc, NeedsKappa(PurePursuitParams(), sc.model, 0.2), RawMeasurements(RawParams(), sc.model, 0.2))


def test_integration_step_adapts_to_any_control_period():
    """0.13 s is not a multiple of 0.05 s. The logged times must still be true times."""
    run = drive(Scenario(LINE, noise=QUIET, sim=SimParams(control_period=0.13)), 5.0)
    assert run.t[1] == pytest.approx(0.13)
    assert run.x[1] - run.x[0] == pytest.approx(0.5 * 0.13, rel=1e-6)


def test_metrics():
    good = compute_metrics(drive(Scenario(LINE, start=OFFSET), 5.0))
    assert good.max_lateral == pytest.approx(1.0, abs=1e-3)
    assert 0 < good.overshoot < 0.5
    assert good.completion_time == pytest.approx(160, abs=1)
    assert math.isnan(good.curve_error)  # no curves on a line

    failed = compute_metrics(drive(Scenario(LINE, start=OFFSET), 2.0))
    assert math.isnan(failed.completion_time) and math.isnan(failed.settling_distance)

    # A long lookahead cuts the corner on a bend that starts and ends straight.
    cutting = compute_metrics(drive(Scenario(Clothoid().build(), noise=QUIET), 8.0))
    assert cutting.curve_error > 0.05


def test_plot_marks_failed_runs():
    runs = [PlottedRun("bad", drive(Scenario(LINE, start=OFFSET), 2.0)), PlottedRun("good", drive(Scenario(LINE), 5.0))]
    names = {trace.name for trace in plot_runs(runs).data}
    assert "bad: DIVERGED" in names and "good" in names


def test_plot_labels_where_a_run_starts_and_stops():
    """A short lookahead loses the circle. The stopping point must not look like the start."""
    path = Circle().build()
    run = drive(Scenario(path), 1.0)
    assert run.status is Status.DIVERGED
    marks = {trace.text[0]: (trace.x[0], trace.y[0]) for trace in plot_runs([PlottedRun("run", run)]).data if trace.text}
    assert marks["start"] == (path.at(0).x, path.at(0).y)
    assert marks["stopped here"] == (run.x[-1], run.y[-1])
