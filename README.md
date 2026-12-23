# Modeling and Control of a Two-Wheeled Inverted Pendulum Robot

**[Read the full report (PDF)](report/TWIP-Control-Report.pdf)**

A nonlinear model of a two-wheeled inverted pendulum robot with a 0 to 3 kg payload, two controllers designed at the 2 kg nominal load (a cascaded PID and an LQR with a Luenberger observer) and four simulation tests on the nonlinear plant. The report compares the two controllers and shows where each one is better.

**Tools:** MATLAB R20xx, Simulink, Control System Toolbox · **Author:** Maher Alaa Aldeen, M.Sc. Mechatronics, University of Duisburg-Essen

![Two-wheeled inverted pendulum schematic and free-body diagrams](figures/Fig01_TWIP_Schematic_FBD.png)

## At a glance

| | |
|---|---|
| Plant | Euler–Lagrange model, 4 states, motor torque limit ±1.5 N·m, payload 0 to 3 kg |
| Open loop | Unstable: poles at ±12.4 rad/s (2 kg), right-half-plane zero at ±5.5 rad/s |
| Controller 1 | Cascaded PID: outer position loop, inner pitch loop, clamping anti-windup |
| Controller 2 | LQR with Q = diag(15, 1, 40, 2), R = 1 and a Luenberger observer (poles −35 to −50 rad/s) |
| Tests | 0.5 m step, payload sweep 0 to 3 kg, initial tilt 5° to 15°, 0.8 N·m torque pulse |
| Report | 28 figures, full MATLAB listings in the appendix |

## Method in three equations

Linearized plant around the upright position, with state $X = [x,\ \dot x,\ \theta,\ \dot\theta]^T$ and input $u$ (motor torque):

$$\dot X = A X + B u$$

LQR gain from the cost function and the Riccati equation:

$$J=\int_0^\infty\left(X^{T}QX+u^{T}Ru\right)dt,\qquad A^{T}P+PA-PBR^{-1}B^{T}P+Q=0,\qquad K=R^{-1}B^{T}P$$

Luenberger observer, which reconstructs the velocities from the measured position and pitch:

$$\dot{\hat X}=A\hat X+Bu+L\,(y-C\hat X),\qquad y=\begin{bmatrix}x\\ \theta\end{bmatrix}$$

## Results at 2 kg

| Test | Metric | Cascaded PID | LQR + observer |
|---|---|---|---|
| 0.5 m step | Overshoot | 28.2 % | 2.1 % |
| 0.5 m step | Rise time 10–90 % | 1.194 s | 1.080 s |
| 0.5 m step | Control effort ∫u² dt | 0.161 | 0.0116 |
| 15° initial tilt | Peak travel | 161.7 mm | 108.4 mm |
| 15° initial tilt | Recovery time | about 12.5 s | 2.61 s |
| 0.8 N·m pulse | Max position deviation | 20.4 mm | 401 mm |
| 0.8 N·m pulse | Max pitch deviation | 1.95° | 25.8° |

**Summary.** The LQR with observer is clearly better for tracking and recovery from initial tilts. The cascaded PID is much better against an unmeasured torque pulse at the actuator, because the observer has no information about the pulse. The same LQR gain with full-state feedback handles the pulse with 19.7 mm, so the observer is the limiting element, not the gain.

## How the work fits together

```mermaid
flowchart LR
    A[Nonlinear model] --> B[Linearization and open-loop analysis]
    B --> C[Cascaded PID]
    B --> D[LQR and observer]
    C --> E[Four tests on the nonlinear plant]
    D --> E
    E --> F[Comparison and discussion]
```

## Key figures

**Cascaded PID: Simulink model.**
![Cascaded PID block diagram](figures/Fig05_Cascaded_Block_Diagram.png)

**LQR with Luenberger observer: Simulink model.**
![LQR and observer block diagram](figures/Fig21_LQR_Observer_Block_Diagram.png)

**LQR payload sweep, 0 to 3 kg with fixed gains.**
![LQR payload sweep](figures/Fig25_LQR_Payload_Sweep.png)

**Torque pulse, cascaded PID.**
![PID disturbance rejection](figures/Fig20_PID_Disturbance_Rejection.png)

**Torque pulse, LQR with observer.**
![LQR disturbance rejection](figures/Fig28_LQR_Disturbance_Rejection.png)

All 28 figures of the report are in [`figures/`](figures/).

## Repository layout

```
report/     full report as PDF
figures/    all figures of the report (Fig01 to Fig28)
matlab/     mathematical derivation, model functions and test scripts
simulink/   Cascade_Control_PID.slx and LQR_Observer.slx
```

Main files in `matlab/`:

| File | Purpose |
|---|---|
| `twip_mathematical_derivation.m` | Derivation of the equations of motion and the linearization |
| `getRobotParams.m` | Parameters and payload-dependent effective values |
| `robotDynamics.m` | Nonlinear state equations |
| `linearizeCentralDiff.m` | Numerical linearization (A and B matrices) |

The remaining scripts initialize the LQR and the observer and run the payload sweep, the pitch recovery and the disturbance tests.

## How to run

1. Open MATLAB and set the current folder to `matlab`.
2. Run `twip_mathematical_derivation` to reproduce the derivation.
3. Open the model in `simulink/` (`Cascade_Control_PID.slx` or `LQR_Observer.slx`), run the initialization script for that controller, then press Run.

The test scripts use the model names `Cascade_Control_PID` and `LQR_Observer` and write results to the MATLAB workspace.

## Limitations

All results are from simulation only: no sensor noise, delay, quantization or hardware validation. Each controller has one tuning, the payload is the only parameter variation, and the disturbance test uses a single pulse at the actuator input. The full list is in Section 8.6 of the report.

## Licence

Code and report: MIT licence.
