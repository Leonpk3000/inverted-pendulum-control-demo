# Rotary Inverted Pendulum | Digital Control Systems

**Embedded C · TI C2000 · MATLAB · Simulink · Digital Control · Python**

An engineering portfolio case study from **SE 420, Digital Control Systems, Fall 2026** at the University of Illinois Urbana-Champaign. My work progressed from motor characterization and digital feedback control to an energy-based swing-up controller, upright state feedback, and state estimation for a Furuta rotary inverted pendulum.

The project combines control theory, embedded firmware, experimental data acquisition, and hardware validation. This repository includes figures reconstructed from my recorded laboratory experiments and an independently runnable balancing simulation.

**Final hardware outcome:** Successfully swung the physical rotary pendulum up and maintained upright balance during the final laboratory experiment.

## My engineering contributions

- **System identification:** Acquired encoder-derived DC motor response data at 5 ms intervals and used MATLAB to develop discrete transfer-function models from measured input/output data.
- **Digital feedback control:** Implemented PI motor velocity tracking, friction compensation, actuator saturation and integral anti-windup. Developed position-control experiments using filtered velocity and switched PD/PID feedback.
- **Signal processing:** Investigated discrete low-pass filters, ADC oversampling, and reference shaping. Evaluated tracking and actuator effort using recorded response traces.
- **State-space control:** Modeled the rotary pendulum in MATLAB/Simulink, discretized the upright model, and designed state-feedback gains and a full-order state observer using pole placement.
- **Embedded implementation:** Implemented hybrid swing-up and balancing logic, angle wrapping, state-estimation updates, and actuator command generation in C. Used TI C2000 interrupt-driven firmware, quadrature encoders, PWM, and serial telemetry.

## Recorded hardware experiments

**5 recordings · 10,193 sample rows · measured data from my saved MATLAB workspaces**

| Experiment | Observed result |
| --- | --- |
| DC motor step-response characterization | 2,000 samples at approximately 5 ms, with a final median velocity of 321.7 rad/s and 10–90% rise time of 0.929 s |
| PI velocity tracking | 2,205 samples over 11.02 s, alternating between −100 and +100 rad/s. Mean absolute error after the first 0.75 s of each reference segment was 5.49 rad/s |
| Reference-filter tracking | 5,988 samples across three captures. Tracking RMSE was 0.1145 V for the direct reference and 0.0527 V / 0.0521 V for the two filtered references |

### DC motor step response

I applied a constant motor command, recorded encoder position-derived velocity, and analyzed the transient and steady-state response. The recorded response provided input for discrete-time plant identification and subsequent controller design.

![Recorded DC motor step response with rise-time interval and actuator command](docs/figures/motor-step-response.png)

### Closed-loop PI velocity tracking

I implemented a PI speed loop with direction-dependent friction compensation and command saturation. The recorded response follows successive positive and negative speed references, including the transient following each direction reversal. The peak absolute control command in this capture was 7.89 controller units.

![Recorded PI velocity tracking with alternating speed reference and control effort](docs/figures/velocity-tracking.png)

### Digital reference shaping

I compared an unfiltered reference with two filter configurations on the ADC-feedback control experiment. These captures show the effect of progressive reference transitions on the output and actuator command.

![Recorded ADC-feedback comparisons with direct and filtered references](docs/figures/reference-filter-comparison.png)

Each RMSE is calculated against that capture's own reference. Because the reference trajectories differ, the values describe tracking in these recordings. See [experiment notes](docs/experiment-notes.md) for signal definitions, metrics, and provenance.

## Final project — rotary inverted pendulum

A rotary arm drives a freely pivoting pendulum. Its upright equilibrium is unstable, so the controller uses two operating modes. Swing-up injects energy toward upright, and local balancing uses estimated states to regulate the coupled arm and pendulum.

```mermaid
flowchart TD
    SET["Arm position target"] --> MODE["Swing-up / balancing supervisor"]
    ENC["Motor and pendulum encoders"] --> EST["Angle processing and state observer"]
    ENC --> ENERGY["Energy-based swing-up"]
    EST --> FB["Discrete state feedback"]
    ENERGY --> MODE
    FB --> MODE
    MODE --> DRIVER["Actuator command / PWM"]
    DRIVER --> PLANT["Rotary arm and pendulum"]
    PLANT --> ENC
    EST --> LOG["Serial telemetry / MATLAB analysis"]
```

The final Lab 9–10 source records my implementation of:

1. A four-state upright plant model and zero-order-hold discretization.
2. State-feedback pole placement and observer pole placement in MATLAB.
3. Energy-based swing-up, capture near upright, transition between control modes, and recovery logic.
4. Angle wrapping and angular velocity estimation from sampled encoder readings.
5. Observer-based feedback and embedded C updates within a 5 ms control interrupt.

I validated swing-up and upright balancing on the physical laboratory pendulum. My final controller implementation documents the control architecture. The numerical measurements above come from the earlier recorded motor and feedback-control experiments. The archived repository has no final balancing-duration measurement or video.

## Runnable balancing simulation

The public Python example uses an illustrative coupled-inertia model linearized near upright. It applies discrete LQR and a steady-state Kalman-style estimator to two noisy angle measurements, with limited torque and an added disturbance. The parameters and control design are independent demonstration assumptions.

![Independent simulation of upright stabilization with angle estimates and torque disturbance](docs/figures/simulated-balance.png)

| Simulation check | Result |
| --- | --- |
| Open-loop spectral radius | 1.0614 (unstable) |
| Closed-loop spectral radius | 0.9842 |
| Observer-error spectral radius | 0.8266 |
| Initial pendulum deviation | 6.0° |
| Pendulum-angle RMS during final second | 0.081° |

These figures demonstrate the behavior of the illustrative local model. The swing-up supervisor described above is part of the course implementation and the public simulation starts near upright.

### Reproduce the simulation

Python 3.11 or later:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python simulation/pendulum_demo.py
python -m unittest discover -s simulation -p 'test_*.py'
```

On Windows, activate the virtual environment with `.venv\Scripts\activate` before running the other commands. The script generates the simulation plot and prints stability and performance metrics.

## Technology stack

| Area | Technology and methods |
| --- | --- |
| Embedded systems | C, TI TMS320F28377S C2000 LaunchPad, Code Composer Studio |
| Real-time control | Timer interrupts, sampled-data feedback, PWM, eQEP, ADC, serial data acquisition |
| Control design | PI/PID, friction compensation, anti-windup, Bode and root-locus analysis, reference shaping, discrete state-space control, state estimation |
| Modeling and analysis | MATLAB, Simulink, Control System Designer, zero-order hold, bilinear discretization |
| Portfolio simulation | Python, NumPy, SciPy, Matplotlib, automated stability and regression checks |

## Project files

- [Experiment and methodology notes](docs/experiment-notes.md)
- [Independent Python balancing simulation](simulation/pendulum_demo.py)
- [Simulation verification](simulation/test_pendulum_demo.py)
- [Experimental and simulation figures](docs/figures/)

This is a standalone portfolio case study. The original course repository contains instructor-provided project infrastructure, lab implementations, SDK files, and MATLAB course workspaces retained privately. The public figures present selected experimental results, and the simulation uses an independently defined system.

For background on rotary pendulum dynamics, see Cazzolato and Prime, *On the Dynamics of the Furuta Pendulum* (2011). [Research article](https://doi.org/10.1155/2011/528341)
