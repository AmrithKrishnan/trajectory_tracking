# LQR with lag and delay feedforward

## The idea

LQR on deviations *from the path*, plus the command the path needs:

    u = kappa_path(s + v Td) + tau v * d(kappa_path)/ds - K * deviations

The first term looks one dead time ahead. The second pushes harder while the
curvature changes, to overcome the lag. With an exact model the errors in bends
nearly vanish (4 mm RMS on the S-curve without noise and bias).

With delay compensation on, the state is already predicted ahead, so the
feedforward does not add the delay a second time.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `max_lateral` | 1 m | Acceptable lateral error. Smaller corrects harder |
| `max_heading_deg` | 20 deg | Acceptable heading error. Smaller adds damping |
| `max_curvature` | 0.2 1/m | Acceptable curvature deviation |
| `max_command` | 0.1 1/m | Acceptable command. Smaller is calmer and slower |

## When it works

A known path and a decent model. Good accuracy with moderate steering.

## How it fails

- The feedforward uses the model. If the real lag differs, bends show it first.
- It follows curvature steps with a spike in the command. Paths need smooth
  curvature.
- A bias leaves an offset without a `_bias` observer.

## On a PLC or microcontroller

Precalculate curvature and its slope along the path. The rest is a table lookup and
five multiplications.
