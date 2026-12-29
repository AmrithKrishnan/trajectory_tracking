# Preview LQR

## The idea

LQR that knows the path ahead. Every upcoming change of curvature is a disturbance
known in advance, and the theory gives the best reaction to each: a gain that
fades with distance. It may start turning before the bend.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `max_lateral` | 1 m | Acceptable lateral error. Smaller corrects harder |
| `max_heading_deg` | 20 deg | Acceptable heading error. Smaller adds damping |
| `max_curvature` | 0.2 1/m | Acceptable curvature deviation |
| `max_command` | 0.1 1/m | Acceptable command. Smaller is calmer and slower |
| `preview_time` | 10 s | How far ahead the path is taken into account |

## When it works

When steering effort matters. On its own cost, which counts error *and* effort, it
beats `lqr_feedforward` on every bend we tried, by 12 to 66 percent.

## How it fails

- It is **less accurate** than `lqr_feedforward` at the same weights (38 mm against
  4 mm RMS on the S-curve without noise and bias). That is not a fault: it gives up
  accuracy for calmer steering, as the weights ask. Lower `max_lateral` to shift
  the balance.
- More than about 10 s of preview adds nothing with these weights.
- It assumes small errors and constant speed over the preview.

## On a PLC or microcontroller

One stored gain per preview step (50 here) and one sum per cycle. Fine for a
microcontroller.
