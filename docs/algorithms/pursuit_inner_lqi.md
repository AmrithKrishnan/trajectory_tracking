# Pure pursuit with an inner LQI loop

## The idea

Two layers. Pure pursuit decides which curvature is wanted. An inner LQI loop makes
the slow steering reach it, by pushing harder than asked at first.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `lookahead` | 5 m | Pure pursuit lookahead of the outer loop |
| `max_curvature_error` | 0.05 1/m | Acceptable curvature error. Smaller pushes the steering harder |
| `max_extra_command` | 0.05 1/m | Acceptable extra command. Smaller is calmer |
| `max_integral` | 0.5 s/m | Acceptable accumulated curvature error. Large values turn the integral off |

## When it works

Adding to an existing pure pursuit when the steering is the weak point. It halves
the entry error on the circle.

## How it fails

- **It cuts corners more than plain pure pursuit** on the S-curve and figure-eight.
  Pure pursuit always turns in early, and slow steering happens to cancel part of
  that. Make the steering faster and the cancellation is lost.
- The inner integral only removes the bias if the observer estimates kappa
  correctly, so use a `_bias` observer.
- `max_curvature_error` = 0.005 without delay compensation gave violent steering.
- With the true lag at three times the model it misses the path.

## On a PLC or microcontroller

Clean separation: the inner loop can live in the steering drive. If curvature is
measured there, no observer is needed.
