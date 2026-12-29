# LQI

## The idea

LQR with the accumulated lateral error as a fourth state, so the optimisation also
chooses the integral gain. It includes the lag and delay feedforward.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `max_lateral` | 1 m | Acceptable lateral error. Smaller corrects harder |
| `max_heading_deg` | 20 deg | Acceptable heading error. Smaller adds damping |
| `max_curvature` | 0.2 1/m | Acceptable curvature deviation |
| `max_command` | 0.1 1/m | Acceptable command. Smaller is calmer and slower |
| `max_integral` | 20 m s | Acceptable accumulated error. Smaller removes offsets faster |
| `band` | 0.5 m | Only integrate when the lateral error is smaller than this |

## When it works

Removes the bias offset with any observer, without needing to estimate the bias.
Among the most accurate controllers at default settings.

## How it fails

- Integral action costs margin: with the true lag at three times the model it
  weaves, while plain LQR does not.
- A small `max_integral` overshoots after a disturbance.
- Combining it with a `_bias` observer means two mechanisms remove the same offset.
  It works here, but one is enough.

## On a PLC or microcontroller

As LQR, plus one integrator with anti-windup.
