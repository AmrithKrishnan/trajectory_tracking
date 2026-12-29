# PID on lateral error

## The idea

    u = path curvature - kp * e - ki * integral(e) - kd * de/dt

From curvature to lateral error the vehicle is a double integrator plus the
steering lag. So P and I alone can never be stable: the D part is what holds the
loop together.

Differencing noisy positions would make a very poor D part. Instead we use
`de/dt = v * sin(heading error)`, which is exact and needs no differencing.

## Parameters

| Parameter | Default | What it does |
|---|---|---|
| `kp` | 0.08 1/m^2 | Curvature per metre of lateral error |
| `ki` | 0.001 1/m^2/s | Integral gain. Removes a steady offset, but costs damping |
| `kd` | 0.8 s/m^2 | Damping. Without it the loop cannot be stable |
| `band` | 0.5 m | Only integrate when the lateral error is smaller than this |
| `feedforward` | 1  | Share of path curvature added |
| `feedforward_time` | 4 s | How early to command a bend. About tau + Td |

## When it works

Familiar and easy to tune by hand. The I part removes the bias offset. With the
defaults, P and D match pure pursuit at 5 m.

## How it fails

- Too little damping is fatal: `kd` = 0.3 misses the path with the default delay.
- The effective damping is `kd * v`, so the gains only suit one speed.
- With the true lag at twice the model value it weaves.

## On a PLC or microcontroller

Standard PID blocks difference their input. Use a block with an external D input,
or write it out. Anti-windup is required.
