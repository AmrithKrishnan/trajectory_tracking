# Regulated pure pursuit

## The idea

Pure pursuit that slows down before and in bends tighter than `slow_radius`. The
lookahead is a time, so it shrinks together with the speed.

Slowing down helps because the steering lag is fixed in seconds: at half the
speed it covers half the distance.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead_time` | 10 s | Lookahead in seconds of driving, so it shrinks when slowing down |
| `lookahead_min` | 2 m | Never look closer than this |
| `slow_radius` | 15 m | Slow down in bends tighter than this radius |
| `slow_ahead` | 3 m | Start slowing this far before the bend |
| `min_speed_fraction` | 0.4  | Lowest speed as a fraction of normal |

## When it works

Tight bends where time does not matter. On the default circle it cut the RMS
error from 0.145 m to 0.063 m, compared with fixed pure pursuit.

## How it fails

- **It wins accuracy by spending time.** Always read the completion time next to
  the error, or the comparison is unfair.
- It changes nothing on a straight line: same offset, same damping.
- Speed changes are limited by `accel_max`. If `slow_ahead` is too short, the bend
  begins before the vehicle has slowed.

## On a PLC or microcontroller

Needs a speed interface. Decide who wins if another function also limits speed;
the lowest request is the usual answer.
