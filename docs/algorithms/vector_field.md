# Vector field guidance

## The idea

Every position around the path has a wanted heading. Far away it points at the
path at `approach_deg`; close by it bends smoothly onto it:

    wanted heading = path heading - approach * (2/pi) * atan(k_path * e)

The controller steers to that heading and also adds the turning rate of the field
itself, which line of sight leaves out.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `approach_deg` | 60 deg | Approach angle when far from the path |
| `k_path` | 0.3 1/m | How sharply the field bends onto the path |
| `k_heading` | 0.4 1/m | Curvature commanded per radian of heading error |
| `feedforward` | 1  | Share of path curvature added |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

Large starting errors, because the approach angle is limited by design.

## How it fails

- `k_path` bends the field. If the field turns more sharply than the steering can
  follow, it weaves: 1.0 per metre with the default delay.
- It uses more steering than line of sight, since the extra term amplifies heading
  noise. Combine it with an observer.
- A bias leaves an offset.

## On a PLC or microcontroller

Cheap. The heading measurement deserves a filter.
