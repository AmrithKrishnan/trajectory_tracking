# Pole placement

## The idea

Describe how the error should die out, as frequency and damping, and calculate the
three feedback gains that produce it:

    u = feedforward - K1 e - K2 heading error - K3 (kappa - path curvature)

The third gain is new compared with the geometric methods. Knowing what the
steering is already doing lets the controller stop pushing in time.

It needs an observer that estimates kappa.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `frequency` | 0.2 rad/s | Speed of the main error dynamics |
| `damping` | 0.8  | Below 1 overshoots, 1 and above does not |
| `third_pole` | 0.4 1/s | Speed of the remaining mode, mostly the steering |

## When it works

You know the model and think in terms of bandwidth. At the default settings it is
one of the most accurate controllers here.

## How it fails

- Asking for more speed than the steering has costs a lot of command: from 0.2 to
  0.5 rad/s, steering variation rose from 2.1 to 8.5.
- The design ignores the dead time, so the real poles are not where you put them
  unless delay compensation is on.
- Without a bias estimate the offset stays. Use a `_bias` observer.

## On a PLC or microcontroller

Calculate the gains offline and store them, per speed if needed. Online it is three
multiplications plus the observer.
