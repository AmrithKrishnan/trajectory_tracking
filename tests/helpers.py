from path_tracking_lab.controllers.pure_pursuit import PurePursuit, PurePursuitParams
from path_tracking_lab.observers.raw import RawMeasurements, RawParams
from path_tracking_lab.plant import PlantParams
from path_tracking_lab.simulator import NoiseParams, RunResult, Scenario, simulate

QUIET = NoiseParams(sigma_xy=0.0, sigma_psi_deg=0.0)
# Pure lag: no delay, no bias, and limits too large to matter.
LAG_ONLY = PlantParams(Td=0.0, d=0.0, u_max=1e6, kappa_rate_max=1e6)


def drive(scenario: Scenario, lookahead: float) -> RunResult:
    period = scenario.sim.control_period
    return simulate(
        scenario,
        PurePursuit(PurePursuitParams(lookahead), scenario.model, period),
        RawMeasurements(RawParams(), scenario.model, period),
    )
