# Line of sight (LOS)

## The idea

Common in ship steering. Aim at a point on the path `lookahead` metres beyond the
closest point, and steer to that heading:

    wanted heading = path heading - atan(e / lookahead)
    u = k_heading * (wanted heading - heading) + path curvature

Pure pursuit ties both gains to one number. Here the approach angle
(`lookahead`) and the heading correction (`k_heading`) are separate.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead` | 5 m | Aim at the path this far ahead. Shorter approaches more steeply |
| `k_heading` | 0.4 1/m | Curvature commanded per radian of heading error |
| `feedforward` | 1  | Share of path curvature added |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

A good first choice when pure pursuit is too inflexible. With the defaults it
matches pure pursuit at 5 m for small errors on a straight line.

## How it fails

- Lookahead 2.5 m weaves with the default delay; 2 m misses the path. With delay
  compensation, 2 m works.
- A bias leaves an offset of about `d * lookahead / k_heading`.

## On a PLC or microcontroller

Very cheap: one atan and a few multiplications.
