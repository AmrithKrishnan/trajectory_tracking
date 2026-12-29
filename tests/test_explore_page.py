"""Drives the real page without a browser, using Streamlit's own test tool."""

from pathlib import Path

import pytest
from streamlit.testing.v1 import AppTest

import path_tracking_lab.ui
from path_tracking_lab.controllers import CONTROLLERS
from path_tracking_lab.paths import PATHS

APP = Path(path_tracking_lab.ui.__file__).with_name("app.py")


@pytest.fixture
def app() -> AppTest:
    return AppTest.from_file(str(APP), default_timeout=30).run()


def metric(app: AppTest, label: str) -> str:
    return next(m.value for m in app.metric if m.label == label)


def test_slider_and_number_box_stay_in_step_and_change_the_result(app):
    assert not app.exception
    before = metric(app, "RMS lateral error")
    app.slider(key="slider.controller.pure_pursuit.lookahead").set_value(3.0).run()
    assert app.number_input(key="box.controller.pure_pursuit.lookahead").value == 3.0
    assert metric(app, "RMS lateral error") != before
    assert "OSCILLATING" in app.warning[0].value
    app.number_input(key="box.controller.pure_pursuit.lookahead").set_value(2.0).run()
    assert app.slider(key="slider.controller.pure_pursuit.lookahead").value == 2.0
    assert "DIVERGED" in app.error[0].value


@pytest.mark.parametrize("path", PATHS)
def test_every_path_runs(app, path):
    app.selectbox(key="path").set_value(path).run()
    assert not app.exception and not app.error
    assert "OK" in app.success[0].value


@pytest.mark.parametrize("end", ["min", "max"])
def test_every_slider_survives_its_extremes(app, end):
    app.toggle(key="model_matches").set_value(False).run()
    keys = [slider.key for slider in app.slider]
    assert len(keys) >= 24
    for key in keys:
        slider = app.slider(key=key)
        original = slider.value
        slider.set_value(getattr(slider, end)).run()
        assert not app.exception, key
        assert app.metric, f"{key} at its {end} gave no result"
        app.slider(key=key).set_value(original).run()


def test_settings_survive_switching_path_and_reset_clears_them(app):
    app.slider(key="slider.start.straight.lateral_offset").set_value(2.0).run()
    app.selectbox(key="path").set_value("circle").run()
    assert app.slider(key="slider.start.circle.lateral_offset").value == 0.0
    app.selectbox(key="path").set_value("straight").run()
    assert app.slider(key="slider.start.straight.lateral_offset").value == 2.0
    app.button(key="reset").click().run()
    assert app.slider(key="slider.start.straight.lateral_offset").value == 1.0


def test_model_starts_from_the_plant_when_separated(app):
    app.slider(key="slider.plant.tau").set_value(5.0).run()
    app.toggle(key="model_matches").set_value(False).run()
    assert app.slider(key="slider.model.tau").value == 5.0
    app.slider(key="slider.plant.tau").set_value(2.0).run()
    assert app.slider(key="slider.model.tau").value == 5.0


def test_pinned_run_stays_while_settings_change(app):
    app.button(key="pin").click().run()
    pinned = app.table[0].value.iloc[:, 1]
    app.slider(key="slider.controller.pure_pursuit.lookahead").set_value(4.0).run()
    table = app.table[0].value
    assert (table.iloc[:, 1] == pinned).all()
    assert table.loc["Tuning"].tolist() == ["hand-tuned", "default"]
    assert table.loc["Changed settings", "Current run"] == "lookahead=4"
    app.button(key="unpin.1").click().run()
    assert app.table[0].value.shape[1] == 1


def test_estimates_view(app):
    app.segmented_control(key="view").set_value("True vs estimated").run()
    assert not app.exception


@pytest.mark.parametrize("group", [0, 1, 2, 3])
def test_every_controller_and_observer_works_on_the_page(app, group):
    for controller in list(CONTROLLERS)[group::4]:
        app.selectbox(key="controller").set_value(controller).run()
        assert not app.exception and app.metric, controller
        assert ("raw" in app.selectbox(key="observer").options) == (not CONTROLLERS[controller].needs)
    for observer in app.selectbox(key="observer").options:
        app.selectbox(key="observer").set_value(observer).run()
        assert not app.exception and app.metric, observer


def test_delay_compensation_and_timing_switches(app):
    before = metric(app, "RMS lateral error")
    app.toggle(key="delay_compensation").set_value(True).run()
    assert metric(app, "RMS lateral error") != before
    app.toggle(key="timing").set_value(True).run()
    assert not app.exception
    assert app.table[0].value.loc["RMS timing error along the path [m]", "Current run"] != "n/a"
    assert "delay compensation" in app.table[0].value.loc["Changed settings", "Current run"]
    app.button(key="reset").click().run()
    assert metric(app, "RMS lateral error") == before
