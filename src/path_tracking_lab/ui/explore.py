"""Page 1: change anything, see the response, pin runs to compare."""

from __future__ import annotations

import math
import re
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import pandas as pd
import streamlit as st

from path_tracking_lab.controllers import CONTROLLERS
from path_tracking_lab.metrics import METRIC_LABELS, MetricParams, Metrics, compute_metrics
from path_tracking_lab.observers import OBSERVERS
from path_tracking_lab.paths import DEFAULT_WAYPOINTS, PATHS, Spline, feasibility
from path_tracking_lab.plant import ModelParams, PlantParams
from path_tracking_lab.plotting import RUN_COLORS, PlottedRun, plot_estimates, plot_runs
from path_tracking_lab.simulator import NoiseParams, RunResult, Scenario, SimParams, StartParams, TimingParams, run_algorithm
from path_tracking_lab.status import Status
from path_tracking_lab.ui.widgets import changed_settings, param_sliders, reset_values, set_values

STATUS_TEXT = {
    Status.OK: "Reached the end of the path.",
    Status.OSCILLATING: "Reached the end, but weaving without settling.",
    Status.OFF_PATH: "Passed the end of the path too far to the side.",
    Status.TIMEOUT: "Never reached the end of the path.",
    Status.DIVERGED: "Lost the path. The run was stopped.",
}


@dataclass(frozen=True)
class Setup:
    """Everything chosen in the sidebar."""

    scenario: Scenario
    path_name: str
    controller: str
    controller_params: object
    observer: str
    observer_params: object
    metric_params: MetricParams
    changes: list[str]  # settings that differ from their defaults
    tuning: str  # "default" or "hand-tuned"


@dataclass(frozen=True)
class Pin:
    label: str
    slot: int  # fixes the colour, so removing one pin does not recolour the others
    run: RunResult
    changes: list[str]
    tuning: str


def _reset_all() -> None:
    reset_values()
    # A table can only be cleared by giving it a new key.
    st.session_state["waypoint_version"] = st.session_state.get("waypoint_version", 0) + 1
    st.session_state["model_matches"] = True
    st.session_state["delay_compensation"] = st.session_state["timing"] = False


def _show_notes(controller: str) -> None:
    """The algorithm's page from docs/, if the package runs from its source folder."""
    page = Path(__file__).parents[3] / "docs" / "algorithms" / f"{controller}.md"
    if page.exists():
        with st.expander(f"About {controller}"):
            st.markdown(re.sub(r"^# ", "#### ", re.sub(r"^## ", "##### ", page.read_text("utf-8"), flags=re.M), flags=re.M))


def _path_controls() -> tuple[str, object]:
    name = st.selectbox("Path", list(PATHS), key="path")
    path_type = PATHS[name]
    with st.expander("Path shape"):
        if path_type is not Spline:
            return name, param_sliders(f"path.{name}", path_type)
        st.caption("Edit, add or delete waypoints. The path passes through them in order.")
        table = st.data_editor(
            pd.DataFrame(DEFAULT_WAYPOINTS, columns=["x [m]", "y [m]"]),
            num_rows="dynamic", hide_index=True, key=f"waypoints.{st.session_state.get('waypoint_version', 0)}",
        )  # fmt: skip
        rows = table.dropna().itertuples(index=False)
        return name, Spline(tuple((float(x), float(y)) for x, y in rows))


def _sidebar() -> Setup:
    """Draw all controls. May raise ValueError for impossible input."""
    st.button("Reset all settings to defaults", on_click=_reset_all, width="stretch", key="reset")
    path_name, path_params = _path_controls()

    controller = st.selectbox("Controller", list(CONTROLLERS), key="controller")
    with st.expander("Controller parameters", expanded=True):
        controller_params = param_sliders(f"controller.{controller}", CONTROLLERS[controller].Params)
    _show_notes(controller)
    needs = CONTROLLERS[controller].needs
    usable = [name for name, cls in OBSERVERS.items() if needs <= cls.provides]
    if st.session_state.get("observer") not in usable:
        st.session_state["observer"] = "raw" if "raw" in usable else "kalman"
    observer = st.selectbox("Observer", usable, key="observer")
    if len(usable) < len(OBSERVERS):
        st.caption(f"{controller} needs an estimate of {', '.join(sorted(needs))}, so raw measurements are not offered.")
    with st.expander("Observer parameters"):
        observer_params = param_sliders(f"observer.{observer}", OBSERVERS[observer].Params)

    delay_compensation = st.toggle(
        "Delay compensation", key="delay_compensation",
        help="Show the controller where the vehicle will be after the dead time, predicted from past commands.",
    )  # fmt: skip
    timing = None
    if st.toggle(
        "Time-based tracking", key="timing",
        help="Off: only be on the path. On: also be at the right point at the right time, by changing speed.",
    ):  # fmt: skip
        with st.expander("Time-based tracking parameters", expanded=True):
            timing = param_sliders("timing", TimingParams)

    with st.expander("Plant (the truth)"):
        plant = param_sliders("plant", PlantParams)
    shared = {name: getattr(plant, name) for name in ModelParams.__dataclass_fields__}
    with st.expander("Model (what the controller believes)"):
        st.session_state.setdefault("model_matches", True)
        matches = st.toggle(
            "Model matches the plant", key="model_matches",
            on_change=lambda: set_values("model", ModelParams(**shared)),
            help="Turn off to study model mismatch. The bias d is never part of the model.",
        )  # fmt: skip
        model = ModelParams(**shared) if matches else param_sliders("model", ModelParams, defaults=shared)

    # Each path remembers its own start, because the straight line is only
    # interesting with an initial offset.
    start_defaults = {"lateral_offset": PATHS[path_name].start_offset}
    with st.expander("Starting position"):
        start = param_sliders(f"start.{path_name}", StartParams, defaults=start_defaults)
    with st.expander("Measurement noise"):
        noise = param_sliders("noise", NoiseParams)
    with st.expander("Simulation"):
        sim = param_sliders("sim", SimParams)
    with st.expander("Scoring"):
        metric_params = param_sliders("metrics", MetricParams)

    tuned = changed_settings(controller_params) + changed_settings(observer_params)
    model_changes = [] if matches else changed_settings(model, shared)
    changes = [
        *tuned,
        *(["delay compensation"] if delay_compensation else []),
        *(["time-based tracking", *changed_settings(timing)] if timing else []),
        *changed_settings(path_params),
        *changed_settings(plant),
        *(f"model {change}" for change in model_changes),
        *changed_settings(start, start_defaults),
        *changed_settings(noise),
        *changed_settings(sim),
    ]
    if isinstance(path_params, Spline) and path_params != Spline():
        changes.append("custom waypoints")
    return Setup(
        Scenario(path_params.build(), plant, model, noise, start, sim, delay_compensation, timing),  # type: ignore[attr-defined]
        path_name, controller, controller_params, observer, observer_params, metric_params,
        changes, "hand-tuned" if tuned else "default",
    )  # fmt: skip


def _pins() -> list[Pin]:
    return st.session_state.setdefault("pins", [])


def _pin_controls(setup: Setup, run: RunResult) -> None:
    pins = _pins()
    free = [slot for slot in range(1, len(RUN_COLORS)) if slot not in {pin.slot for pin in pins}]

    def add() -> None:
        extra = "".join(f", {change}" for change in setup.changes[:3]) + (", ..." if len(setup.changes) > 3 else "")
        label = f"Pin {free[0]}: {setup.controller} + {setup.observer} on {setup.path_name}{extra}"
        pins.append(Pin(label, free[0], run, setup.changes, setup.tuning))

    columns = st.columns(len(RUN_COLORS) + 1)
    columns[0].button("Pin this run", on_click=add, disabled=not free, type="primary", key="pin",
                      help=f"Keep this run on the plots while you change settings. Up to {len(RUN_COLORS) - 1}.")  # fmt: skip
    for column, pin in zip(columns[1:], pins):
        column.button(f"Remove pin {pin.slot}", key=f"unpin.{pin.slot}", on_click=pins.remove, args=(pin,),
                      help=", ".join(pin.changes) or "all defaults")  # fmt: skip


def _show(value: object) -> str:
    if isinstance(value, float):
        return "n/a" if math.isnan(value) else f"{value:.4g}"
    return str(value)


def _metrics_table(columns: dict[str, tuple[Metrics, list[str], str]]) -> pd.DataFrame:
    table = {}
    for label, (metrics, changes, tuning) in columns.items():
        values = asdict(metrics)
        cells = {f"{name} [{unit}]" if unit else name: _show(values[key]) for key, (name, unit) in METRIC_LABELS.items()}
        table[label] = cells | {"Tuning": tuning, "Changed settings": ", ".join(changes) or "none"}
    return pd.DataFrame(table)


def _results(setup: Setup) -> None:
    started = time.perf_counter()
    run = run_algorithm(
        setup.scenario,
        CONTROLLERS[setup.controller], setup.controller_params,
        OBSERVERS[setup.observer], setup.observer_params,
    )  # fmt: skip
    metrics = compute_metrics(run, setup.metric_params)
    elapsed = time.perf_counter() - started

    show = {Status.OK: st.success, Status.OSCILLATING: st.warning}.get(run.status, st.error)
    show(f"**{run.status.value.upper()}** {STATUS_TEXT[run.status]}")
    plant = setup.scenario.plant
    check = feasibility(setup.scenario.path, plant.v, plant.tau, plant.u_max, plant.kappa_rate_max, plant.d)
    if not check.feasible:
        st.warning(
            f"No controller can follow this path exactly. It needs a command of {check.peak_command:.3f} 1/m "
            f"(limit {plant.u_max:g}) and a curvature rate of {check.peak_curvature_rate:.3f} 1/m/s "
            f"(limit {plant.kappa_rate_max:g})."
        )

    headline = ("rms_lateral", "max_lateral", "overshoot", "steering_variation", "completion_time")
    for column, key in zip(st.columns(len(headline)), headline):
        name, unit = METRIC_LABELS[key]
        text = _show(getattr(metrics, key))
        column.metric(name, text if text == "n/a" else f"{text} {unit}")

    left, right = st.columns(2)
    view = left.segmented_control("View", ["Tracking", "True vs estimated"], default="Tracking", key="view")
    axis = right.segmented_control("Plot against", ["Time", "Distance"], default="Time", key="axis")
    _pin_controls(setup, run)

    pins = _pins()
    by_distance = axis == "Distance"
    if view == "True vs estimated":
        figure = plot_estimates(run, by_distance)
    else:
        runs = [PlottedRun(pin.label, pin.run, RUN_COLORS[pin.slot]) for pin in pins]
        figure = plot_runs([*runs, PlottedRun("Current run", run)], by_distance)
    # Keeps the zoom while sliders move, but starts fresh on another path or view.
    figure.update_layout(uirevision=f"{setup.path_name} {view} {axis}")
    st.plotly_chart(figure, theme=None, key="figure")

    columns = {"Current run": (metrics, setup.changes, setup.tuning)}
    for pin in pins:
        columns[pin.label] = (compute_metrics(pin.run, setup.metric_params), pin.changes, pin.tuning)
    st.table(_metrics_table(columns))
    st.caption(
        f"Simulated and scored in {1e3 * elapsed:.0f} ms. n/a means the score does not apply or was never reached. "
        "Compute time is for this PC running Python, not for a PLC."
    )


def page() -> None:
    st.title("Explore")
    try:
        with st.sidebar:
            setup = _sidebar()
        _results(setup)
    except ValueError as error:
        st.error(f"Cannot run this combination: {error}")
