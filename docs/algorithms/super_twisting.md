# Super-twisting

## The idea

Sliding mode with the switching moved inside an integral, so the command itself is
continuous:

    u = command that stays on the surface - k1 * sqrt(|distance|) * sign - integral
    d(integral)/dt = k2 * sign(distance)

The integral learns a constant disturbance.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `slope` | 0.15 1/s | How fast errors shrink once on the sliding surface |
| `k1` | 0.15 1/sqrt(m) | Square-root term. Pulls towards the surface |
| `k2` | 0.002 1/m/s | Integral of the sign. Cancels a steady disturbance |

## When it works

It rejects the bias in its own sliding variable and tracks accurately in bends.

## How it fails

- The square root has infinite slope at zero, so noise near the surface is
  amplified. It has the highest steering variation of the model-based controllers
  at default settings.
- The integral acts on the *estimated* sliding distance. If the bias misleads the
  observer, an offset of about 0.05 m remains.
- Delay compensation made it more active, not calmer.

## On a PLC or microcontroller

One integrator with anti-windup and one square root. Needs a clean curvature
estimate.
