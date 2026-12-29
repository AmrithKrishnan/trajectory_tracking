# Sliding mode with boundary layer

## The idea

Define a combination of the errors that is zero when everything decays nicely (the
sliding surface). Push towards it with full authority on either side:

    u = command that stays on the surface - authority * sat(distance / boundary)

A pure switch would chatter, so inside `boundary` it becomes proportional.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `slope` | 0.15 1/s | How fast errors shrink once on the sliding surface |
| `authority` | 0.1 1/m | Size of the switching command. Must exceed the disturbance |
| `boundary` | 0.1 1/m | Width of the smooth zone. Narrower rejects more but chatters |

## When it works

The theory promises rejection of any disturbance smaller than `authority`, as long
as the actuator responds instantly.

## How it fails

- **Ours does not respond instantly.** Lag and delay rule out a narrow boundary:
  0.02 per metre raised steering variation from 1.4 to 21 without delay
  compensation. The run still counts as `ok`, because the lateral error stays
  small. Always look at steering variation.
- With a boundary wide enough to be calm, it is a linear controller in disguise and
  the promised robustness is gone: the bias offset stays without a `_bias`
  observer.

## On a PLC or microcontroller

Easy to calculate, hard on the actuator. Watch for wear on valves and relays.
