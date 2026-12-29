# Pure pursuit, fixed lookahead

## The idea

Pick a goal point on the path a fixed distance `Ld` ahead. Steer along the one
circular arc that starts in your current direction and passes through it:

    u = 2 * y_goal / Ld^2

`y_goal` is how far the goal point lies to your left.

For small errors on a straight line, with lateral error `e` and heading error
`psi_e`, this becomes

    u = -(2 / Ld^2) * e  -  (2 / Ld) * psi_e

So it is a PD controller on lateral error in disguise. `Ld` sets both gains at
once, and there is no way to choose them separately.

## Parameters

| Parameter | Effect |
|---|---|
| `lookahead` | Shorter: tighter tracking, less damping, more noise in the command. Longer: calmer, cuts corners, larger offset from a steering bias |

## When it works

Smooth paths, steering that is fast compared with `Ld / v`, and no need for
high accuracy. It needs no kappa estimate and no vehicle model.

## How it fails

**Too short a lookahead weaves.** With a steering lag and nothing else, the
closed loop is

    tau s^3 + s^2 + (2 v / Ld) s + 2 v^2 / Ld^2 = 0

and the Routh criterion gives a simple rule: stable only if **Ld > v tau**
(1.5 m with the defaults). Dead time makes this much worse. With Td = 1 s and a
0.2 s control period the limit is about **2.9 m**, so `v tau` alone is not a
safe design rule. Being just above the limit is not enough either: phase margin
is about 12 degrees at 4 m and 20 degrees at 5 m.

**The stability rule only holds for small errors.** With Ld = 2 m and no dead
time the rule says stable, and a 0.5 m starting offset does settle. A 1 m offset
diverges. The larger command pushes the steering into its rate limit, which acts
like extra lag. Without the rate limit, the 1 m case settles as well. So always
test with the largest error you expect, not just a small one.

**A steering bias leaves a steady offset.** The vehicle only drives straight if
the command cancels the bias, and a non-zero command needs a non-zero error:

    offset = d * Ld^2 / 2

That is 62.5 mm at Ld = 5 m. There is no integral action to remove it.

Delay compensation helps here: with it, 2.5 m still settles from a 1 m offset.

**The two failures pull in opposite directions.** Damping wants a long
lookahead, the offset wants a short one. This is the reason to look at the
other algorithms.

## On a PLC or microcontroller

- A handful of multiplications and one division per step.
- The path search costs more than the control law. Store the path as a table
  and search only near the last index, as `projection.py` does.
- Guard the division when the goal point is close, and decide what happens at
  the end of the path. Here the path continues in a straight line.
- Single precision is enough if coordinates are relative to a local origin.
  Large map coordinates in 32-bit floats lose centimetres.
