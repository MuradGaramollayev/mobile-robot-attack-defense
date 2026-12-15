# mobile-robot-attack-defense

Simulation of a small mobile robot under sensor and command attacks, with and without defences.

[![CI](https://github.com/MuradGaramollayev/mobile-robot-attack-defense/actions/workflows/ci.yml/badge.svg)](https://github.com/MuradGaramollayev/mobile-robot-attack-defense/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

> Reimplementation (2026) of my 2025 project for the Mobile Robots course. The original code was lost.

A differential-drive robot follows a figure of eight. An operator steers it over a radio link, and the robot estimates its pose with an extended Kalman filter (EKF) from wheel odometry, a gyro and four beacons. After 20 seconds an attack starts. The project measures how far the robot leaves its path.

![Trajectories](docs/figures/trajectories.png)

## How it works

```mermaid
flowchart LR
    OP[Operator] -->|signed command<br/>with counter| L[Link check<br/>HMAC, counter, rate]
    AT[Attacker] -.->|forged or replayed| L
    L --> SS{Safe stop?}
    SS --> R[Robot]
    R --> S[Odometry, gyro,<br/>beacons]
    AT -.->|bias| S
    S --> G[Chi-square gate]
    G --> E[EKF]
    E --> OP
    G --> SS
```

| Attack | Defence |
|---|---|
| Bias on odometry or gyro | Each reading is compared with the filter's prediction. If the squared normalised innovation exceeds the 99.9 % chi-square limit, the reading is dropped |
| Bias on both at once, or an estimate that beacons contradict | Safe stop that needs a manual restart |
| Injected commands | HMAC-SHA-256 tag |
| Replayed commands | Strictly increasing counter inside the signed frame |
| Blocked link | Safe stop after 0.5 s without a valid command |
| Extreme but authentic commands | Limits on speed, on change per step and on command rate |

## Results

Mean of 30 seeds, from `python -m robot_defense.reproduce` ([results/results.json](results/results.json)). Deviation is the largest distance from the planned path while the robot moves. Without any attack it is 0.08 m.

| Attack | Deviation, no defence | Deviation, defended | Outcome with defence |
|---|---|---|---|
| Odometry bias (0.3 m/s, 0.4 rad/s) | 0.65 m | 0.09 m | Continues |
| Gyro bias (0.4 rad/s) | 0.23 m | 0.08 m | Continues |
| Both biases | 0.69 m | 0.04 m | Stops after 0.8 m of travel |
| Command injection | 7.03 m | 0.08 m | Continues |
| Command replay | 5.89 m | 0.08 m | Continues |
| Command blocking | 5.63 m | 0.03 m | Stops after 0.7 m of travel |

In the two cases that end in a stop, the deviation covers only the short time before the robot stands still.

### Where the defence is weak

A gate catches large errors. A moderate bias slips through part of the time and pulls the estimate away. The sweep shows the effect for a bias on wheel speed:

![Bias sweep](docs/figures/bias_sweep.png)

| Speed bias (m/s) | 0.05 | 0.10 | 0.15 | 0.20 | 0.30 |
|---|---|---|---|---|---|
| No defence (m) | 0.13 | 0.23 | 0.34 | 0.44 | 0.65 |
| With defence (m) | 0.14 | 0.35 | 0.35 | 0.20 | 0.08 |

Around 0.10 m/s the gated filter is worse than the plain one. Once the estimate is wrong, the gate starts to reject the correct beacon readings. My first version had no protection against this and the estimate ran away completely. The safe stop after three rejected beacons limits the damage, but does not remove it.

## Quick start

```bash
pip install -e ".[dev]"
python -m robot_defense.reproduce
pytest
```

## Limitations

- Simulation only. Noise levels and robot parameters are assumptions, not measurements.
- Beacons are trusted. An attacker who spoofs them as well is not covered.
- Slow or moderate sensor bias is only partly handled, as shown above. A cumulative test such as CUSUM would be the next step.
- The HMAC key is a constant in the simulation. Key distribution is out of scope.

## Project status and history

Reimplementation from December 2026 of a course project from 2025. An AI coding assistant was used, as the commit trailers show.

## License

[MIT](LICENSE)
