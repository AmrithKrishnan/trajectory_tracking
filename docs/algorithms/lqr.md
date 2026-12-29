# LQR

## The idea

Instead of choosing poles, say how much each deviation matters. LQR finds the gains
that minimise the total of

    (e / max_lateral)^2 + (heading / max_heading)^2 + (kappa / max_curvature)^2 + (u / max_command)^2

Each weight is a deviation you would just accept (Bryson's rule). Only ratios
matter: doubling all four numbers changes nothing.

This version is a pure regulator: it pulls the curvature itself to zero.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `max_lateral` | 1 m | Acceptable lateral error. Smaller corrects harder |
| `max_heading_deg` | 20 deg | Acceptable heading error. Smaller adds damping |
| `max_curvature` | 0.2 1/m | Acceptable curvature deviation |
| `max_command` | 0.1 1/m | Acceptable command. Smaller is calmer and slower |

## When it works

Straight lines. It is mainly here for comparison with `lqr_feedforward`.

## How it fails

- **It runs wide in bends**, by about 1.5 m on the default circle. A bend needs
  steady curvature, and this controller sees that as an error. The run is marked
  `off_path`. This is not a tuning problem.
- The guaranteed margins of LQR do not cover dead time.
- A bias leaves an offset without a `_bias` observer.

## On a PLC or microcontroller

Solve for the gains offline. Online it is three multiplications plus the
observer.
