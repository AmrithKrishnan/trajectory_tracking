# Cascade

## The idea

Nested loops, as in a servo drive:

1. Lateral error gives a wanted heading (P + I, limited to `max_angle_deg`).
2. Heading error gives a wanted curvature.
3. Optional: curvature error pushes the steering harder (`k_curvature`).

Each inner loop should be clearly faster than the one around it.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `k_lateral` | 0.2 rad/m | Outer loop: heading correction per metre of lateral error |
| `ki_lateral` | 0.003 rad/m/s | Outer loop integral. Removes a steady offset |
| `max_angle_deg` | 40 deg | Largest approach angle the outer loop may ask for |
| `k_heading` | 0.4 1/m | Middle loop: curvature per radian of heading error |
| `k_curvature` | 0  | Inner loop: speeds up the steering. Needs an observer that provides kappa |
| `band` | 0.5 m | Only integrate when the lateral error is smaller than this |
| `feedforward` | 1  | Share of path curvature added |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

You can commission it step by step, from the inside out. The approach angle has an
explicit limit.

## How it fails

- Slow steering leaves little room between the loops: `k_lateral` = 0.4 already
  misses the path with the default delay, while 0.2 is fine.
- `k_curvature` does nothing without an observer that estimates kappa.
- With the true lag at twice the model value it weaves.

## On a PLC or microcontroller

The natural fit for PLC function blocks. Pass the limits from inner to outer loops
so that the outer integrator stops when an inner loop saturates.
