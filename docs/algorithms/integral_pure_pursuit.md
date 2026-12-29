# Pure pursuit with integral action

## The idea

Pure pursuit minus the accumulated lateral error:

    u = pure pursuit - ki * integral(e dt)

The integral grows until the error is gone. In steady state it supplies the
command that cancels the steering bias.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead` | 5 m | Distance to the goal point. Longer is calmer but cuts corners and reacts late |
| `ki` | 0.001 1/m^2/s | Integral gain. Removes a steady offset, but costs damping |
| `band` | 0.5 m | Only integrate when the lateral error is smaller than this |

## When it works

Anywhere pure pursuit works but a constant offset is not acceptable.

## How it fails

- It removes damping that pure pursuit hardly has. With the true steering lag at
  twice the model value it already weaves; plain pure pursuit does not.
- In bends it also integrates corner cutting, and then pushes the wrong way after
  the bend. The lane change shows this.
- It needs time: with the default gain the offset fades over tens of seconds.

## On a PLC or microcontroller

Anti-windup is essential: stop integrating at the command limit (done here) and
at standstill. Decide when to reset it, for example when a new path starts.
