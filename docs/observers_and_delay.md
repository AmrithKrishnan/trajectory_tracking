# Observers, delay compensation and time-based tracking

## Why an observer?

Position and heading are measured with noise. The steering curvature kappa is not
measured at all, but the model-based controllers need it. An observer runs a copy
of the vehicle model next to the real one, driven by the same commands, and gently
pulls it towards the measurements. The copy then also reveals what is not measured.

It receives the command *after* clamping. Otherwise it would believe in steering
that never happened.

| Observer | Where the correction gain comes from |
|---|---|
| `raw` | No observer: noisy measurements, no kappa |
| `luenberger` | You choose how fast errors die out |
| `kalman` | You describe the noise; the best constant gain follows |
| `ekf` | Like Kalman, but recalculates the gain each step and uses position to improve heading |

`luenberger` and `kalman` estimate heading, curvature and bias from the heading
measurement alone, because that part of the vehicle is exactly linear. They filter
position separately. The EKF treats everything together, at a higher computing cost.

## The `_bias` versions

They also estimate the constant curvature bias d. This matters more than the choice
between Luenberger, Kalman and EKF:

- Without it, the observer explains the bias as something else. Its kappa is wrong,
  and every controller without integral action keeps an offset.
- With it, a controller can cancel d directly.

The price is slower convergence and more noise in the estimates. A wrong model lag
also ends up in the bias estimate while turning.

### Parameters of `luenberger` and `luenberger_bias`

| Parameter | Default | What it does |
|---|---|---|
| `speed` | 0.5 1/s | How fast heading and curvature errors die out. Faster lets more noise in |
| `position_speed` | 0.5 1/s | How fast position errors die out |
| `bias_speed` | 0.15 1/s | How fast the bias estimate converges |

### Parameters of `kalman`, `ekf` and their `_bias` versions

| Parameter | Default | What it does |
|---|---|---|
| `sigma_xy` | 0.02 m | Assumed position noise |
| `sigma_psi_deg` | 0.5 deg | Assumed heading noise |
| `drift_xy` | 0.01 m/sqrt(s) | Distrust in predicted position. Higher follows measurements more |
| `drift_psi_deg` | 0.1 deg/sqrt(s) | Distrust in predicted heading |
| `drift_kappa` | 0.002 1/m/sqrt(s) | Distrust in predicted curvature |
| `drift_d` | 0.0002 1/m/sqrt(s) | How quickly the bias may wander. Higher converges faster but noisier |

`bias_speed` and `drift_d` exist only in the `_bias` versions.

## Delay compensation

A command sent now acts Td later. So show the controller the state the vehicle will
have *then*. This can be calculated, because every command that acts until then has
already been sent.

It works with any controller. With raw measurements the predictor guesses kappa from
past commands. The prediction also moves the point from which the path is read, so
feedforward terms look less far ahead by the same amount.

What we measured, with a 1 m starting offset on a straight line:

- **At gentle default settings it changes little**, and is sometimes slightly worse,
  because prediction amplifies noise.
- **It allows tighter settings.** Pure pursuit works down to 2.5 m instead of 3.5 m,
  line of sight down to 2 m instead of 3 m.

It relies on the model's Td, tau and v. Separate model and plant in the user
interface to see what happens when they are wrong.

## Path following or time-based tracking?

**Path following** asks: am I on the line? How far along does not matter.

**Time-based tracking** also asks: am I where I should be *by now*? The reference
moves along the path at the planned speed. Being late can only be fixed by driving
faster, so this needs speed control. Steering stays the same.

| Parameter | Default | What it does |
|---|---|---|
| `gain` | 0.1 1/s | Extra speed per metre behind the reference |
| `head_start` | 2 m | How far ahead the reference starts |

Use it to meet another machine or a schedule. Avoid it otherwise: catching up means
driving faster, and at higher speed the same steering lag covers more metres.

## On a PLC or microcontroller

- Luenberger and constant-gain Kalman: a few multiplications per state. Calculate
  the gains offline.
- EKF: small matrix operations every cycle. Use double precision, or keep the
  covariance symmetric as the code does.
- Delay compensation: a ring buffer of commands and a short loop. The buffer must
  hold what was really sent, also after a restart or manual mode.
