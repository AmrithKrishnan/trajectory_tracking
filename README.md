# Path tracking lab

Simulate, tune and compare path-following controllers on a slow vehicle with
lag, dead time and limits in its steering. The vehicle is generic.

**Status: phase 1 of 7.** Plant, paths, simulator, fixed-lookahead pure pursuit,
metrics and one plot. The interactive Streamlit pages come next.

## Install (Windows, Python 3.11 or newer)

    py -m venv .venv
    .venv\Scripts\activate
    python -m pip install -e ".[dev]"
    python -m pytest

## Try it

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
