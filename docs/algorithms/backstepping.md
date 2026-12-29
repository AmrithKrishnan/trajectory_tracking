# Backstepping (Lyapunov)

## The idea

Build the controller one state at a time, making sure an "energy" of the errors
always falls:

1. If heading were free to choose, which heading shrinks the lateral error?
2. Which curvature turns the vehicle to that heading?
3. Which command brings the lagging steering to that curvature?

Step 3 needs the derivative of the result of step 2. A small filter provides it
(called dynamic surface control).

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `k_lateral` | 0.15 1/m | Step 1: approach angle per metre of lateral error |
| `k_heading` | 0.25 1/m | Step 2: how fast the heading follows the approach angle |
| `k_curvature` | 0.4 1/s | Step 3: how fast the curvature follows its target |
| `weight` | 0.02 1/m^2 | Trade-off between lateral and heading error in the energy function |
| `filter_time` | 1 s | Smooths the curvature target so that it can be differentiated |

## When it works

When you want a stability argument that also covers large errors.

## How it fails

- The proof assumes no delay, no limits and an exact model. We have all three.
- Five parameters with overlapping effects make it the hardest here to tune.
- At the defaults it runs noticeably less accurately in bends than pole placement,
  because `filter_time` adds lag.
- `k_curvature` = 2 without delay compensation gave violent steering.

## On a PLC or microcontroller

Similar cost to feedback linearisation. The filter must start at the current target
to avoid a jump at switch-on.
