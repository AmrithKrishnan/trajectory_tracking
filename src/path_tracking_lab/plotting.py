"""Plotly figures. Returns figures only, so any front end can show them."""

from __future__ import annotations

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from path_tracking_lab.simulator import RunResult

# Colours follow the signal, in every figure.
ACTUAL = "#257de0"
COMMAND = "#f47230"
REFERENCE = "#8a8a8a"
INK = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"


def plot_run(run: RunResult) -> go.Figure:
    """One run: the path driven, both errors, and steering."""
    fig = make_subplots(
        rows=3,
        cols=2,
        specs=[[{"rowspan": 3}, {}], [None, {}], [None, {}]],
        column_widths=[0.45, 0.55],
        horizontal_spacing=0.09,
        vertical_spacing=0.1,
        subplot_titles=("Path driven", "Lateral error (positive = left of path)", "Heading error", "Steering curvature"),
    )
    path = run.scenario.path
    # Drawing every 2 cm sample would be slow and look no different.
    points = np.arange(path.on_path.start, path.on_path.stop)[::10]

    def line(x, y, name, color, row, col, unit, dash="solid", legend=False):  # type: ignore[no-untyped-def]
        fig.add_trace(
            go.Scatter(
                x=x, y=y, name=name, mode="lines", showlegend=legend, legendgroup=name,
                line={"color": color, "width": 2, "dash": dash},
                hovertemplate=f"%{{y:.3f}} {unit}",
            ),
            row=row, col=col,
        )  # fmt: skip

    line(path.x[points], path.y[points], "reference path", REFERENCE, 1, 1, "m", "dash", legend=True)
    line(run.x, run.y, "actual", ACTUAL, 1, 1, "m", legend=True)
    line(run.t, run.lateral_error, "actual", ACTUAL, 1, 2, "m")
    line(run.t, np.degrees(run.heading_error), "actual", ACTUAL, 2, 2, "deg")
    line(run.t, run.u, "commanded", COMMAND, 3, 2, "1/m", legend=True)
    line(run.t, run.kappa, "actual", ACTUAL, 3, 2, "1/m")
    line(run.t, run.kappa_ref, "reference path", REFERENCE, 3, 2, "1/m", "dash")

    fig.update_xaxes(gridcolor=GRID, zeroline=False, tickfont_color=MUTED)
    fig.update_yaxes(gridcolor=GRID, zerolinecolor="#bbbbbb", tickfont_color=MUTED)
    # Equal scales, except on a nearly straight path where that would flatten the plot.
    if np.ptp(path.y[path.on_path]) > 0.05 * path.length:
        fig.update_yaxes(scaleanchor="x", scaleratio=1, row=1, col=1)
    else:
        fig.layout.annotations[0].text = "Path driven (y axis stretched)"
    fig.update_xaxes(title_text="x [m]", row=1, col=1)
    fig.update_yaxes(title_text="y [m]", row=1, col=1)
    for row, unit in enumerate(("m", "deg", "1/m"), start=1):
        fig.update_yaxes(title_text=unit, row=row, col=2)
        fig.update_xaxes(matches="x2", row=row, col=2)
    fig.update_xaxes(title_text="time [s]", row=3, col=2)
    fig.update_layout(
        title=f"{run.controller} with {run.observer} measurements: {run.status.value.upper()}",
        hovermode="x unified",
        plot_bgcolor="white",
        paper_bgcolor="white",
        font={"color": INK, "family": "system-ui, sans-serif"},
        legend={"orientation": "h", "y": -0.1},
        height=720,
        margin={"l": 60, "r": 30, "t": 90, "b": 60},
    )
    return fig
