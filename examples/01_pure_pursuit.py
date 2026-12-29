"""Drive one path with fixed-lookahead pure pursuit, print the scores, show a plot.

    python examples/01_pure_pursuit.py
    python examples/01_pure_pursuit.py --path figure_eight --lookahead 3
"""

import argparse
from dataclasses import asdict

from path_tracking_lab.controllers.pure_pursuit import PurePursuit, PurePursuitParams
from path_tracking_lab.metrics import compute_metrics
from path_tracking_lab.observers.raw import RawMeasurements, RawParams
from path_tracking_lab.paths import PATHS
from path_tracking_lab.plant import PlantParams
from path_tracking_lab.plotting import PlottedRun, plot_runs
from path_tracking_lab.simulator import NoiseParams, Scenario, StartParams, simulate

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--path", choices=PATHS, default="straight")
parser.add_argument("--lookahead", type=float, default=5.0, help="m")
parser.add_argument("--delay", type=float, default=1.0, help="true dead time, s")
parser.add_argument("--offset", type=float, help="start this far left of the path, m")
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--save", metavar="FILE.html", help="write the plot to a file instead of opening it")
args = parser.parse_args()

path_type = PATHS[args.path]
scenario = Scenario(
    path=path_type().build(),
    plant=PlantParams(Td=args.delay),
    noise=NoiseParams(seed=args.seed),
    start=StartParams(lateral_offset=path_type.start_offset if args.offset is None else args.offset),
)
period = scenario.sim.control_period
run = simulate(
    scenario,
    PurePursuit(PurePursuitParams(lookahead=args.lookahead), scenario.model, period),
    RawMeasurements(RawParams(), scenario.model, period),
)
for name, value in asdict(compute_metrics(run)).items():
    print(f"{name:22} {value if isinstance(value, str) else format(value, '.4g')}")

figure = plot_runs([PlottedRun("this run", run)])
if args.save:
    figure.write_html(args.save)
else:
    figure.show()
