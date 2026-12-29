"""Plotly figures. Returns figures only, so any front end can show them.

Colour always identifies the run. Within one run, line style tells signals apart.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from path_tracking_lab.paths import Array
from path_tracking_lab.simulator import RunResult
from path_tracking_lab.status import Status

# Chosen to stay distinguishable with colour-blind vision. Keep the order.
RUN_COLORS = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac")
REFERENCE = "#8a8a8a"
INK = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"


@dataclass(frozen=True)
class PlottedRun:
    label: str
    run: RunResult
    color: str = RUN_COLORS[0]

    @property
    def name(self) -> str:
        """The label, plus the status unless the run is fine."""
        status = self.run.status
        return self.label if status is Status.OK else f"{self.label}: {status.value.upper()}"


def _style(fig: go.Figure, height: int) -> None:
    fig.update_xaxes(gridcolor=GRID, zeroline=False, tickfont_color=MUTED)
    fig.update_yaxes(gridcolor=GRID, zerolinecolor="#bbbbbb", tickfont_color=MUTED)
    fig.update_annotations(font_size=14)
    fig.update_layout(
        hovermode="x unified",
        plot_bgcolor="white",
        paper_bgcolor="white",
        font={"color": INK, "family": "system-ui, sans-serif"},
        legend={"orientation": "h", "yanchor": "bottom", "y": 1.06, "x": 0},
        height=height,
        margin={"l": 60, "r": 20, "t": 90, "b": 50},
    )


def _line(x: Array, y: Array, name: str, color: str, unit: str, **options) -> go.Scatter:  # type: ignore[no-untyped-def]
    style = {"color": color, "width": options.pop("width", 2), "dash": options.pop("dash", "solid")}
    return go.Scatter(
        x=x, y=y, name=name, mode="lines", line=style, legendgroup=name, hovertemplate=f"%{{y:.3f}} {unit}", **options
    )


def plot_runs(runs: Sequence[PlottedRun], against_distance: bool = False) -> go.Figure:
    """Path driven, both errors and steering, with any number of runs overlaid.

    A speed plot is added when any run changes its speed.

    Later runs are drawn on top. The horizontal axis of the right-hand plots is
    time, or distance along the path if `against_distance` is set.
    """
    show_speed = any(np.ptp(item.run.v) > 1e-6 for item in runs)
    rows = 4 if show_speed else 3
    fig = make_subplots(
        rows=rows,
        cols=2,
        specs=[[{"rowspan": rows}, {}], *[[None, {}]] * (rows - 1)],
        column_widths=[0.42, 0.58],
        horizontal_spacing=0.08,
        vertical_spacing=0.09,
        subplot_titles=(
            "Path driven",
            "Lateral error (positive = left of path)",
            "Heading error",
            "Curvature: actual (thick), commanded (thin), path (dashed)",
            *(["Speed"] if show_speed else []),
        ),
    )

    drawn: list[RunResult] = []
    for item in runs:
        run, path = item.run, item.run.scenario.path
        # Runs usually share a path; draw each different one only once.
        if any(path.x.shape == r.scenario.path.x.shape and np.array_equal(path.x, r.scenario.path.x)
               and np.array_equal(path.y, r.scenario.path.y) for r in drawn):  # fmt: skip
            continue
        points = np.arange(path.on_path.start, path.on_path.stop)[::10]  # every 20 cm is plenty
        fig.add_trace(
            _line(path.x[points], path.y[points], "reference path", REFERENCE, "m", showlegend=not drawn, dash="dash"),
            row=1, col=1,
        )  # fmt: skip
        horizontal = run.s if against_distance else run.t
        fig.add_trace(
            _line(horizontal, run.kappa_ref, "reference path", REFERENCE, "1/m", showlegend=False, dash="dash"),
            row=3, col=2,
        )  # fmt: skip
        drawn.append(run)

    for item in runs:
        run, name, color = item.run, item.name, item.color
        horizontal = run.s if against_distance else run.t
        fig.add_trace(_line(run.x, run.y, name, color, "m"), row=1, col=1)
        ends = [(0, "start", "circle")]
        if run.status not in (Status.OK, Status.OSCILLATING):
            ends.append((-1, "stopped here", "x"))
        for i, text, symbol in ends:
            fig.add_trace(
                go.Scatter(
                    x=[run.x[i]], y=[run.y[i]], mode="markers+text", name=name, legendgroup=name, showlegend=False,
                    text=[text], textposition="top center", textfont_color=INK, cliponaxis=False,
                    marker={"symbol": symbol, "size": 11, "color": color}, hovertemplate=text,
                ),
                row=1, col=1,
            )  # fmt: skip
        hidden = {"showlegend": False}
        fig.add_trace(_line(horizontal, run.lateral_error, name, color, "m", **hidden), row=1, col=2)
        fig.add_trace(_line(horizontal, np.degrees(run.heading_error), name, color, "deg", **hidden), row=2, col=2)
        fig.add_trace(
            _line(horizontal, run.u, name, color, "1/m commanded", width=1, opacity=0.5, **hidden), row=3, col=2
        )
        fig.add_trace(_line(horizontal, run.kappa, name, color, "1/m actual", **hidden), row=3, col=2)
        if show_speed:
            fig.add_trace(_line(horizontal, run.v, name, color, "m/s", **hidden), row=4, col=2)

    # Equal scales, except on nearly straight paths where that would flatten the plot.
    if all(np.ptp(r.scenario.path.y[r.scenario.path.on_path]) > 0.05 * r.scenario.path.length for r in drawn):
        fig.update_yaxes(scaleanchor="x", scaleratio=1, row=1, col=1)
    else:
        fig.layout.annotations[0].text = "Path driven (y axis stretched)"
    fig.update_xaxes(title_text="x [m]", row=1, col=1)
    fig.update_yaxes(title_text="y [m]", row=1, col=1)
    for row, unit in enumerate(("m", "deg", "1/m", "m/s")[:rows], start=1):
        fig.update_yaxes(title_text=unit, row=row, col=2)
        fig.update_xaxes(matches="x2", row=row, col=2)
    fig.update_xaxes(title_text="distance along path [m]" if against_distance else "time [s]", row=rows, col=2)
    _style(fig, height=720 if rows == 3 else 900)
    return fig


def plot_estimates(run: RunResult, against_distance: bool = False) -> go.Figure:
    """True against estimated states on the left, their difference on the right."""
    horizontal = run.s if against_distance else run.t
    bias = np.full_like(run.t, run.scenario.plant.d)
    states = (
        ("x", "m", run.x, run.x_est),
        ("y", "m", run.y, run.y_est),
        ("Heading", "deg", np.degrees(run.psi), np.degrees(run.psi_est)),
        ("Curvature", "1/m", run.kappa, run.kappa_est),
        ("Curvature bias d", "1/m", bias, run.d_est),
    )
    titles = [title for name, *_ in states for title in (name, f"{name}: estimate minus truth")]
    fig = make_subplots(rows=len(states), cols=2, subplot_titles=titles, vertical_spacing=0.06, horizontal_spacing=0.08)
    for row, (_, unit, truth, estimate) in enumerate(states, start=1):
        first = {"showlegend": row == 1}
        fig.add_trace(_line(horizontal, estimate, "estimated", RUN_COLORS[1], unit, **first), row=row, col=1)
        fig.add_trace(_line(horizontal, truth, "true", RUN_COLORS[0], unit, **first), row=row, col=1)
        fig.update_yaxes(title_text=unit, row=row, col=1)
        if np.isnan(estimate).all():
            # Draw an invisible line so that the empty panel still has axes.
            fig.add_trace(go.Scatter(x=horizontal, y=bias * 0, opacity=0, showlegend=False, hoverinfo="skip"), row=row, col=2)
            fig.add_annotation(text="not estimated by this observer", showarrow=False, font_color=MUTED,
                               x=0.5, y=0.7, xref="x domain", yref="y domain", row=row, col=2)  # fmt: skip
        else:
            fig.add_trace(
                _line(horizontal, estimate - truth, "difference", MUTED, unit, width=1.5, **first), row=row, col=2
            )
    # Autoscaling a constant gives +-1, which would make a real bias look like zero.
    largest = np.nanmax(np.abs(np.concatenate([bias, run.d_est])))
    fig.update_yaxes(range=[-1.5 * max(largest, 0.002), 1.5 * max(largest, 0.002)], row=len(states), col=1)
    fig.update_xaxes(matches="x")
    for col in (1, 2):
        fig.update_xaxes(title_text="distance along path [m]" if against_distance else "time [s]", row=len(states), col=col)
    _style(fig, height=1000)
    return fig
