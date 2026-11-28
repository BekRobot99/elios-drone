# Delta Robot: Adaptive Control and Kalman Filtering (simulation)

Python simulation of a 3-DOF rotary Delta parallel robot.

> This is a simulation-only reimplementation. The physical parameters are
> illustrative, and the results below are not hardware measurements.

## Contents
| File | What it does |
|---|---|
| `delta_robot/kinematics.py` | Closed-form inverse and forward kinematics, analytic Jacobian |
| `delta_robot/dynamics.py` | Simplified dynamics (lumped forearm mass, friction) |
| `delta_robot/kalman.py` | Per-joint constant-acceleration Kalman filter with optional chi-square gate |
| `delta_robot/control.py` | PD baseline and Slotine-Li style adaptive controller |
| `delta_robot/trajectory.py` | Circular reference with a smooth start |
| `delta_robot/simulation.py` | Closed loop at 1 kHz with noisy, quantised encoders |

## Run
```bash
pip install -r requirements.txt
python -m unittest discover -s tests -t .
python scripts/run_demo.py      # prints metrics, writes plots to results/
```

## Method
The controller does not know the 200 g payload or the true friction. With
`e = q - q_ref` and `s = ed + lambda * e`, it applies
`tau = nominal(q, qd_r, qdd_r) + Y a_hat - K s` and updates
`a_hat_dot = -Gamma Y^T s`, with a dead zone and bounds on the estimates.

The filter gate rejects a reading when `innovation^2 / S > 10.83`
(chi-square, 1 degree of freedom, 99.9 %).

## Simulated results
12 s run, seed 0, RMS tool position error after 6 s:

| Case | Error [mm] |
|---|---|
| PD + gravity compensation + Kalman | 2.368 |
| Adaptive + finite-difference velocity | 0.059 |
| Adaptive + Kalman | 0.050 |
| Adaptive + Kalman, 0.5 % encoder spikes | 0.881 |
| Adaptive + gated Kalman, 0.5 % spikes | 0.050 |

![Tracking error](results/tracking_error.png)

## Limitations
- Forearm inertia, joint flexibility, backlash, actuator delay and joint limits are not modelled.
- The error is computed from the simulated true state, so it says nothing about real accuracy.
- The adaptive estimates are not guaranteed to converge to the true parameters.
- Gains are hand-picked and the PD baseline is not exhaustively tuned.
- A hard gate can lock out valid readings after a long disturbance; there is no recovery logic.
