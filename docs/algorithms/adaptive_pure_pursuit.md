# Pure pursuit, adaptive lookahead

## The idea

Same steering law as pure pursuit, but the lookahead changes while driving:

    Ld = lookahead_time * v / (1 + curvature_gain * sharpest curvature ahead)

then limited to the minimum and maximum. Faster means looking further, because
the steering lag covers more metres. Bends shorten it, which reduces corner
cutting.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead_time` | 10 s | Lookahead on a straight, in seconds of driving |
| `curvature_gain` | 3 m | How much bends shorten the lookahead. 0 turns this off |
| `lookahead_min` | 3.5 m | Never look closer than this |
| `lookahead_max` | 12 m | Never look further than this |

## When it works

Paths that mix straights and bends. In our default runs it beat the fixed 5 m
lookahead on the circle, S-curve and figure-eight, but not on the lane change.

## How it fails

- `lookahead_min` can hide a mistake. Below about 2.9 m the loop is unstable
  with the default lag and delay, so the minimum is a safety limit, not a detail.
- Damping changes as the lookahead changes. Test in the sharpest bend.
- A steering bias still leaves an offset of about `d * Ld^2 / 2`.

## On a PLC or microcontroller

Smooth the curvature or limit how fast the lookahead may change. A jump in
lookahead is a jump in the command.
