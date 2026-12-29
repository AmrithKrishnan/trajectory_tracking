# Pure pursuit with curvature feedforward

## The idea

Take the path curvature from the map and use pure pursuit only for errors.

Pure pursuit on a bend already commands the bend's curvature. Adding the map
curvature on top would count it twice. So this controller also works out what
pure pursuit would command from a perfect position on the path, and subtracts it:

    u = path curvature ahead + (pure pursuit here - pure pursuit if perfect)

On a straight line it is identical to pure pursuit.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead` | 5 m | Distance to the goal point. Longer is calmer but cuts corners and reacts late |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

Bends with a well-known map. The curvature is read `feedforward_time` ahead, so
the slow steering starts in time.

## How it fails

- Same stability limit and same bias offset as pure pursuit.
- Relies on good curvature data. Curvature from a noisy map is noisy itself.
- A wrong `feedforward_time` turns in early or late.

## On a PLC or microcontroller

Store curvature in the path table; do not differentiate positions online.
