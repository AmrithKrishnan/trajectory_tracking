# Stanley

## The idea

Look at a virtual front axle, `wheelbase` metres ahead of the reference point.
Turn the front wheel parallel to the path, plus a correction for that point's
lateral error:

    wheel angle = -heading error - atan(k * front error / v)
    u = tan(wheel angle) / wheelbase  (+ path curvature)

The generic vehicle has no real wheelbase, so here it is a tuning parameter: it
sets how strongly heading errors are corrected. The original law has no
feedforward; set `feedforward` to 0 for that.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `k` | 0.1 1/s | Lateral error gain. Higher closes the error faster with less damping |
| `wheelbase` | 4 m | Distance from the reference point to a virtual front axle. Longer is calmer |
| `softening` | 0 m/s | Keeps the gain finite at very low speed |
| `feedforward` | 1  | Share of path curvature added. The original Stanley law has 0 |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

It tolerated the largest lag error of the geometric methods: with the true lag at
three times the model it still settled, where the pure pursuit family did not.

## How it fails

- The calm default leaves the largest bias offset of the geometric methods, about
  0.11 m. Raising `k` reduces it but adds steering activity.
- It assumes fast steering. With the default delay, `k` = 0.6 weaves.
- Dividing by speed makes it nervous near standstill. Use `softening`.

## On a PLC or microcontroller

Cheap. Use atan2 so that zero speed is safe, and limit the wheel angle before
calling tan.
