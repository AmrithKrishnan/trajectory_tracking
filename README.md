# Path tracking lab

Simulate, tune and compare path-following controllers on a slow vehicle with
lag, dead time and limits in its steering. The vehicle is generic.

**Status: phase 2 of 7.** Plant, paths, simulator, metrics, fixed-lookahead pure
pursuit and the interactive Explore page. More algorithms come next.

## Install (Windows, Python 3.11 or newer)

    py -m venv .venv
    .venv\Scripts\activate
    python -m pip install -e ".[dev]"
    python -m pytest

## Explore page

    path-lab

This opens the page in your browser, reachable from this PC only. Stop it with
Ctrl+C. Every parameter in the sidebar has a slider and a number box for exact
values.

Things to try:

1. Press **Pin this run**, then move `lookahead` from 5 to 3. The same change
   that sharpens the reaction makes it weave.
2. Under **Plant**, move `Td` to 0. The weave at 3 m settles again.
3. Under **Plant**, move `d`. The vehicle settles beside the path, by
   `d * lookahead^2 / 2`.
4. Under **Starting position**, use `Td` = 0, `lookahead` = 2.2, and compare a
   `lateral_offset` of 1 and 2.

The model toggle has no visible effect yet, except for the command limit
`u_max`: pure pursuit uses no vehicle model. It matters from phase 3 on.

## Without the page

    python examples/01_pure_pursuit.py
    python examples/01_pure_pursuit.py --path figure_eight
    python examples/01_pure_pursuit.py --lookahead 3
    python examples/01_pure_pursuit.py --lookahead 2.2 --delay 0 --offset 1
    python examples/01_pure_pursuit.py --lookahead 2.2 --delay 0 --offset 2

The first line settles about 6 cm beside the path. The third one weaves. The
last two differ only in the starting offset: 1 m settles, 2 m loses control
because the steering hits its rate limit.

## How it fits together

    path -> observer -> controller -> clamp -> plant

| File | Job |
|---|---|
| `params.py` | Declares each tunable number with range, unit and description |
| `plant.py` | The true vehicle, and separately what the controller believes about it |
| `paths.py` | Paths by arc length, and a check that the vehicle can follow them |
| `projection.py` | Closest path point, lateral and heading error |
| `observers/`, `controllers/` | Interchangeable parts, one file per algorithm |
| `simulator.py` | Runs one controller on one path |
| `status.py`, `metrics.py` | How a run ended, and its scores |
| `plotting.py` | Plotly figures |
| `ui/` | Streamlit pages. Nothing else depends on this folder |

Positive always means left: lateral error, heading error and curvature.

## How a run can end

| Status | Meaning |
|---|---|
| `ok` | Reached the end of the path within tolerance |
| `oscillating` | Reached the end, but weaving without settling |
| `off_path` | Passed the end of the path too far to the side |
| `timeout` | Never reached the end |
| `diverged` | Lateral error above 5 m, or a command that is not a number |

`ok` does not mean well tuned. Look at the plot as well.

## Algorithms

- [Pure pursuit, fixed lookahead](docs/algorithms/pure_pursuit.md)
