# Pure pursuit plus a small LQR correction

## The idea

Pure pursuit gives the nominal command. LQR adds a correction that can never exceed
`max_correction`:

    u = pure pursuit - clamp(LQR feedback, max_correction)

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `max_lateral` | 1 m | Acceptable lateral error. Smaller corrects harder |
| `max_heading_deg` | 20 deg | Acceptable heading error. Smaller adds damping |
| `max_curvature` | 0.2 1/m | Acceptable curvature deviation |
| `max_command` | 0.1 1/m | Acceptable command. Smaller is calmer and slower |
| `lookahead` | 6 m | Lookahead of the nominal pure pursuit command |
| `max_correction` | 0.03 1/m | The LQR part can never exceed this. 0 gives plain pure pursuit |

## When it works

A careful way to add model-based control to a proven controller: with a wrong model
the damage is bounded. It clearly improved pure pursuit in bends.

## How it fails

- Both parts correct the same error, so the total gain is higher than either
  design. That is why the default lookahead is 6 m, longer than usual.
- A bias larger than `max_correction` cannot be cancelled.
- A lookahead of 2.5 m misses the path without delay compensation.

## On a PLC or microcontroller

The limit is easy to argue in a safety review. Setting it to 0 returns to the old
behaviour.
