# Path tracking lab

Simulate, tune and compare path-following controllers on a slow vehicle with
lag, dead time and limits in its steering. The vehicle is generic.

**Status: phase 4 of 7.** 22 controllers, 7 observers, delay compensation and the
interactive Explore page. The Compare page and auto-tuner come next.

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

5. Choose `lqr_feedforward`. Compare the observers `kalman` and `kalman_bias`: only
   the second lets the vehicle settle on the path.
6. Choose `sliding_mode` and shrink `boundary` to 0.02. The error stays small, but
   look at the steering.
7. Choose `lqr` on the circle. Without feedforward it runs 1.5 m wide.

Controllers that need an estimate of the steering curvature only offer observers
that provide one.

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

    path -> observer -> (delay prediction) -> controller -> clamp -> plant

| File | Job |
|---|---|
| `params.py` | Declares each tunable number with range, unit and description |
| `plant.py` | The true vehicle, and separately what the controller believes about it |
| `paths.py` | Paths by arc length, and a check that the vehicle can follow them |
| `projection.py` | Closest path point, lateral and heading error |
| `prediction.py` | Command history and delay compensation |
| `linear.py` | Linear models, pole placement, LQR |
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

- **Pure pursuit family:** [pure_pursuit](docs/algorithms/pure_pursuit.md), [adaptive_pure_pursuit](docs/algorithms/adaptive_pure_pursuit.md), [integral_pure_pursuit](docs/algorithms/integral_pure_pursuit.md), [feedforward_pure_pursuit](docs/algorithms/feedforward_pure_pursuit.md), [regulated_pure_pursuit](docs/algorithms/regulated_pure_pursuit.md)
- **Guidance:** [stanley](docs/algorithms/stanley.md), [line_of_sight](docs/algorithms/line_of_sight.md), [integral_line_of_sight](docs/algorithms/integral_line_of_sight.md), [vector_field](docs/algorithms/vector_field.md)
- **Classical and nonlinear:** [pid](docs/algorithms/pid.md), [cascade](docs/algorithms/cascade.md), [pole_placement](docs/algorithms/pole_placement.md), [feedback_linearisation](docs/algorithms/feedback_linearisation.md), [backstepping](docs/algorithms/backstepping.md), [sliding_mode](docs/algorithms/sliding_mode.md), [super_twisting](docs/algorithms/super_twisting.md)
- **Optimal:** [lqr](docs/algorithms/lqr.md), [lqr_feedforward](docs/algorithms/lqr_feedforward.md), [lqi](docs/algorithms/lqi.md), [preview_lqr](docs/algorithms/preview_lqr.md)
- **Hybrids:** [pursuit_inner_lqi](docs/algorithms/pursuit_inner_lqi.md), [pursuit_plus_lqr](docs/algorithms/pursuit_plus_lqr.md)

Also see [observers, delay compensation and time-based tracking](docs/observers_and_delay.md).
