# Integral line of sight (ILOS)

## The idea

Line of sight aimed at a shifted path. The shift grows until the lateral error is
zero:

    wanted heading = path heading - atan((e + sigma * I) / lookahead)
    dI/dt = lookahead * e / ((e + sigma * I)^2 + lookahead^2)

The integral grows slowly when the error is large, so it largely protects itself
against windup. It was designed for ships in a steady current.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead` | 5 m | Aim at the path this far ahead. Shorter approaches more steeply |
| `k_heading` | 0.4 1/m | Curvature commanded per radian of heading error |
| `feedforward` | 1  | Share of path curvature added |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |
| `sigma` | 0.05 m/s | Integral strength. Higher removes a steady offset faster, with less damping |

## When it works

Constant disturbances. It removed the bias offset for every `sigma` we tried from
0.05 to 0.3 m/s, without new weaving.

## How it fails

- It overshoots after a large initial error, because the shift must unwind.
- It inherits the lookahead limits of line of sight.

## On a PLC or microcontroller

One extra state. Bound it anyway, and reset it when the path changes.
