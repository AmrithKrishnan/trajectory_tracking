"""Runs one controller on one path. Knows nothing about any user interface.

Each control step:
    measure -> observer -> (delay prediction) -> projection -> controller -> clamp -> plant
The plant is then integrated with its own smaller step until the next control
step. The command is held constant in between, as on a real controller.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from path_tracking_lab.controllers.base import Controller, PathPreview
from path_tracking_lab.observers.base import Measurement, Observer
from path_tracking_lab.params import param
from path_tracking_lab.paths import Array, Path
from path_tracking_lab.plant import ModelParams, Plant, PlantParams, clamp
from path_tracking_lab.prediction import DelayPredictor
from path_tracking_lab.projection import Projector
from path_tracking_lab.status import Status, is_oscillating


@dataclass(frozen=True)
class NoiseParams:
    sigma_xy: float = param(0.02, 0.0, 0.5, "m", "Position noise, 1 sigma on each axis")
    sigma_psi_deg: float = param(0.5, 0.0, 10.0, "deg", "Heading noise, 1 sigma")
    seed: int = param(0, 0, 1000, "-", "Random seed. The same seed gives the same noise")


@dataclass(frozen=True)
class StartParams:
    lateral_offset: float = param(0.0, -5.0, 5.0, "m", "Start this far left of the path")
    heading_offset_deg: float = param(0.0, -90.0, 90.0, "deg", "Start turned left by this much")
    kappa: float = param(0.0, -0.2, 0.2, "1/m", "Steering curvature at the start")


@dataclass(frozen=True)
class SimParams:
    dt: float = param(0.05, 0.005, 0.1, "s", "Largest plant integration step. Shortened if needed so that a whole number fits in one control period")
    control_period: float = param(0.2, 0.05, 2.0, "s", "Time between controller updates")
    diverged_at: float = param(5.0, 1.0, 20.0, "m", "Lateral error at which a run counts as diverged")
    arrival_tolerance: float = param(0.5, 0.05, 5.0, "m", "Largest lateral error at the end that still counts as arriving")
    timeout_factor: float = param(2.0, 1.1, 5.0, "-", "Give up after this many times the ideal duration")


@dataclass(frozen=True)
class TimingParams:
    """Optional time-based tracking: be at the right place at the right time.

    Path following only asks "am I on the line?". Time-based tracking also asks
    "am I at the point where I should be by now?". That second question can only
    be answered by changing speed, so this mode adds a simple speed loop. The
    steering controller stays the same.
    """

    gain: float = param(0.1, 0.0, 0.5, "1/s", "Extra speed per metre behind the moving reference")
    head_start: float = param(2.0, -10.0, 10.0, "m", "How far ahead of the vehicle the reference starts")

    def reference(self, t: float, v: float) -> float:
        """Arc length where the vehicle should be at time t."""
        return self.head_start + v * t

    def speed_request(self, t: float, s: float, v: float) -> float:
        return max(0.0, v + self.gain * (self.reference(t, v) - s))


@dataclass(frozen=True)
class Scenario:
    """Everything about a run except the algorithm being tested.

    For a fair comparison, give the same Scenario to every algorithm.
    """

    path: Path
    plant: PlantParams = field(default_factory=PlantParams)
    model: ModelParams = field(default_factory=ModelParams)
    noise: NoiseParams = field(default_factory=NoiseParams)
    start: StartParams = field(default_factory=StartParams)
    sim: SimParams = field(default_factory=SimParams)
    delay_compensation: bool = False
    timing: TimingParams | None = None  # None means plain path following


@dataclass(frozen=True)
class RunResult:
    """Logged signals, one entry per control step. True values unless noted."""

    scenario: Scenario
    controller: str
    observer: str
    status: Status
    t: Array
    x: Array
    y: Array
    psi: Array
    kappa: Array
    v: Array
    s: Array
    lateral_error: Array
    heading_error: Array
    kappa_ref: Array
    timing_error: Array  # m behind the moving reference; nan without time-based tracking
    u: Array  # clamped command
    u_wanted: Array  # before clamping
    rate_limited: Array  # 1 where the steering was at its rate limit
    x_est: Array
    y_est: Array
    psi_est: Array
    kappa_est: Array  # nan when the observer does not provide it
    d_est: Array  # nan when the observer does not provide it
    compute_time: Array  # s of observer + projection + controller


def run_algorithm(
    scenario: Scenario,
    controller: type[Controller],
    controller_params: Any,
    observer: type[Observer],
    observer_params: Any,
) -> RunResult:
    """Build the parts with the scenario's model and control period, then simulate."""
    period = scenario.sim.control_period
    return simulate(
        scenario,
        controller(controller_params, scenario.model, period),
        observer(observer_params, scenario.model, period),
    )


def simulate(scenario: Scenario, controller: Controller, observer: Observer) -> RunResult:
    missing = controller.needs - observer.provides
    if missing:
        raise ValueError(f"{controller.name} needs {sorted(missing)}, which observer {observer.name} does not provide")

    sc, sim, path = scenario, scenario.sim, scenario.path
    substeps = math.ceil(sim.control_period / sim.dt - 1e-9)
    dt = sim.control_period / substeps
    for part in (controller, observer):
        if not math.isclose(part.dt, sim.control_period, rel_tol=1e-9):
            raise ValueError(f"{part.name} was built for a period of {part.dt} s, not {sim.control_period} s")

    origin = path.at(0.0)
    offset = sc.start.lateral_offset
    plant = Plant(
        sc.plant,
        dt,
        x=origin.x - offset * math.sin(origin.psi),
        y=origin.y + offset * math.cos(origin.psi),
        psi=origin.psi + math.radians(sc.start.heading_offset_deg),
        kappa=sc.start.kappa,
    )

    max_steps = math.ceil(sim.timeout_factor * path.length / sc.plant.v / sim.control_period)
    # A wrong assumed speed acts like a speed sensor with a scale error.
    speed_scale = sc.model.v / sc.plant.v
    # All noise is drawn up front and looked up by time step. Every algorithm
    # therefore sees the same noise, whatever it does.
    rng = np.random.default_rng(sc.noise.seed)
    sigma = [sc.noise.sigma_xy, sc.noise.sigma_xy, math.radians(sc.noise.sigma_psi_deg)]
    noise = (rng.standard_normal((max_steps, 3)) * sigma).tolist()

    controller.reset()
    observer.reset()
    predictor = DelayPredictor(sc.model, sim.control_period) if sc.delay_compensation else None
    # Separate projectors: one follows the true position, for scoring only. The
    # other follows the estimate and is all the controller gets.
    true_projector, estimated_projector = Projector(path), Projector(path)

    status = Status.TIMEOUT
    log: list[tuple[float, ...]] = []
    u = 0.0
    for k in range(max_steps):
        t = k * sim.control_period
        true = plant.motion
        truth = true_projector.update(true.x, true.y, true.psi)
        if truth.s >= path.length:
            arrived = abs(truth.lateral_error) <= sim.arrival_tolerance
            status = Status.OK if arrived else Status.OFF_PATH
            break

        nx, ny, npsi = noise[k]
        measurement = Measurement(true.x + nx, true.y + ny, true.psi + npsi, plant.v * speed_scale)

        started = time.perf_counter()
        est = observer.step(measurement, u)
        seen = predictor.step(est, u) if predictor else est
        here = estimated_projector.update(seen.x, seen.y, seen.psi)
        u_wanted = controller.step(seen, PathPreview(path, here))
        v_request = controller.speed_request()
        if sc.timing:
            # Judge timing by where we are now, not by the predicted position.
            catch_up = sc.timing.speed_request(t, here.s - seen.v * seen.lead, sc.model.v)
            v_request = catch_up if v_request is None else min(v_request, catch_up)
        compute_time = time.perf_counter() - started

        failed = not math.isfinite(u_wanted) or abs(truth.lateral_error) > sim.diverged_at
        # A non-finite wish must not reach the plant; the run ends here anyway.
        u = clamp(u_wanted, sc.model.u_max) if math.isfinite(u_wanted) else 0.0
        log.append((
            t, true.x, true.y, true.psi, true.kappa, plant.v,
            truth.s, truth.lateral_error, truth.heading_error, truth.kappa_ref,
            sc.timing.reference(t, sc.plant.v) - truth.s if sc.timing else math.nan,
            u, u_wanted, float(plant.rate_limited),
            est.x, est.y, est.psi,
            math.nan if est.kappa is None else est.kappa,
            math.nan if est.d is None else est.d,
            compute_time,
        ))  # fmt: skip
        if failed:
            status = Status.DIVERGED
            break
        v_true_request = None if v_request is None else v_request / speed_scale
        for _ in range(substeps):
            plant.step(u, v_true_request)

    columns = np.array(log).T
    t_log, lateral_error = columns[0], columns[7]
    if status is Status.OK and is_oscillating(t_log, lateral_error, sc.plant.tau + sc.plant.Td):
        status = Status.OSCILLATING
    return RunResult(sc, controller.name, observer.name, status, *columns)
