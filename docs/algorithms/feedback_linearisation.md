# Feedback linearisation

## The idea

The error equations contain sines, cosines and the path curvature. This controller
calculates the command that cancels all of them, so that what remains is linear:

    e''' = -3 p e'' - 3 p^2 e' - p^3 e        (three equal poles at -p)

For small errors it is the same as pole placement with three equal poles.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `pole` | 0.2 1/s | Speed of the resulting error dynamics (three equal poles) |

## When it works

Large heading errors, where the linear controllers use the wrong geometry.

## How it fails

- It cancels the *model*, not the vehicle. Any mismatch remains.
- Steering has no effect on lateral error at 90 degrees heading error. The code
  limits that case, but the approach is weak there.
- `pole` = 0.5 without delay compensation gave wild steering (variation 25,
  against 1.4 at the default) while the error still looked fine.

## On a PLC or microcontroller

Needs trigonometry and one guarded division. Check all limits: the cancelling terms
can become large.
