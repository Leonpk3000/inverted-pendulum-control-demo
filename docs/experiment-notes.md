# Experiment and methodology notes

The engineering work was completed across the Fall 2026 digital control laboratory sequence. The portfolio figures were replotted from numeric arrays in my archived experimental MATLAB workspaces. Timestamp offsets were subtracted to express each capture in elapsed seconds. Original workspaces and course implementations remain in the private course repository.

## Experiment evidence

| Stage | Evidence reviewed | Engineering contribution |
| --- | --- | --- |
| Motor and sensor interface | Embedded source for the early labs | Encoder reading, PWM command generation, timed sampling, and serial acquisition |
| Digital signal processing | MATLAB filter model and ADC/interrupt implementation | Continuous-to-discrete filter conversion, step/frequency-response analysis, and sample averaging |
| Motor identification | 2,000-row step-response measurement | Collect motor input/output data and develop discrete plant models |
| Velocity feedback | Serial capture of 2,205 velocity/reference/command samples | PI feedback, friction compensation, command limit, and anti-windup |
| Position control | Embedded C implementation and Control System Designer session | Filtered derivative, PD/PID mode switching, and root-locus design |
| ADC-feedback tracking | Three MATLAB captures with direct and filtered references | Reference shaping, oversampled analog feedback, PID control, and recorded tracking comparison |
| Rotary pendulum swing-up and balance | Lab 9 source, final revision, and author-confirmed hardware outcome | Model-based state feedback, energy-based swing-up, switching and capture logic, successful physical swing-up and upright balancing |
| State estimation | Lab 10 revision, MATLAB observer design, and Simulink observer model | Discrete observer gain design, state-estimate updates, and observer-based C feedback |

## Recorded data and metrics

### Motor step-response data

The encoder interface returns rotary position in radians. Firmware derives motor velocity from finite differences between position samples and stores time, angular velocity, and actuator command. The record contains 2,000 rows with a nominal 5 ms sample period. The actuator command is 5 throughout the capture. The command is reported in controller units because the record has no direct motor-terminal voltage measurement.

The steady velocity is the median of the final one-second interval, 321.73 rad/s. The rise time is the difference between the first 10% and 90% crossings of that velocity using linear interpolation, 0.929 s. The span from the first to last sample is 9.995 s.

### Velocity tracking data

The saved serial capture contains 2,205 samples across approximately 11.02 s. The source serial format of the velocity-control experiment identifies the three channels as measured velocity, velocity reference, and control command. The reference alternates between +100 and −100 rad/s. This is a velocity-loop recording saved during the transition between the velocity and position control labs.

Full-record tracking RMSE is 39.05 rad/s, including the large errors immediately after the reference changes direction. The mean absolute error calculated on samples at least 0.75 s into each recorded reference segment is 5.49 rad/s. The peak absolute command is 7.89 controller units.

### Reference-filter tracking data

The ADC feedback is recorded in volts. The three serial channels are ADC-derived feedback, the reference supplied to the controller, and actuator command. The direct-reference capture contains 2,001 samples. The two filtered captures contain 1,994 and 1,993 samples. Each spans approximately 10 s.

| Recording | RMSE against its own reference (V) | Peak absolute command |
| --- | ---: | ---: |
| Direct reference | 0.11446 | 3.225 |
| Filtered run A | 0.05270 | 3.211 |
| Filtered run B | 0.05210 | 3.294 |

The underlying workspace names identify the two runs as filter variants 5 and 6. The figures label these as A and B because run-specific controller metadata is unavailable. Each trace begins at its original capture phase. The filtered references change more gradually, so the RMSE values characterize each recording under its own command trajectory.

The logged traces do not include plant calibration to physical displacement, and the actuator command values are controller units.

## Final controller implementation

The final course source models the four states of a coupled rotary arm and pendulum. Upright feedback gains are designed by discrete pole placement. The state observer uses encoder angle measurements and the commanded input to estimate the unmeasured states.

During swing-up, the controller uses pendulum energy and motion direction to choose actuator effort. The switching logic evaluates whether the pendulum is near upright and the balancing command is acceptable. The balancing controller regulates the states using feedback, with recovery logic to return to swing-up if the demand becomes excessive.

The final embedded implementation uses a nominal 5 ms control interrupt. The earlier motor velocity/position control loops use nominal 1 ms timer intervals while serial captures are generally sampled at about 5 ms. Course-provided drivers handle the hardware interfaces.

The final physical experiment achieved swing-up and upright self-balancing, as confirmed by the project author. The repository preserves evidence of the controller implementation and iteration through the Lab 10 revision. The archived values available for the figures are earlier motor and ADC-feedback experiments. No quantified swing-up time, upright-hold duration, or final hardware video was retained in the inspected repository.

## Independent local stabilization model

The simulation uses a simplified two-degree-of-freedom model linearized near upright. With arm and pendulum angles collected as q, the model can be expressed as

```text
M q_ddot + D q_dot = G q + [torque, 0]^T
```

The symmetric positive-definite inertia matrix M and diagonal damping D are illustrative. G contains the destabilizing gravitational term for the upright pendulum. The model uses angular coordinates and an idealized motor torque input without electrical motor dynamics. These assumptions support a small-angle, local demonstration.

The program discretizes the model with a zero-order hold, designs a discrete LQR gain using the algebraic Riccati equation, and estimates the full state using two noisy angular measurements and a steady-state covariance-based gain. The simulation caps command torque and introduces a brief external torque disturbance.

The nominal closed-loop and observer-error eigenvalues are checked against the unit circle. An automated test also verifies finite trajectories, command limits, and a small final-second pendulum-angle RMS for the stated initial condition. This is an illustrative simulation with a fixed random seed.

For the underlying rotary-pendulum dynamics, see [Cazzolato and Prime (2011)](https://doi.org/10.1155/2011/528341). The numeric discretization and Riccati solvers use [SciPy's signal](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.cont2discrete.html) and [linear algebra](https://docs.scipy.org/doc/scipy/reference/generated/scipy.linalg.solve_discrete_are.html) APIs.
