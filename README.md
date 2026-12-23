# Modeling and Control of a Two-Wheeled Inverted Pendulum Robot

**[Read the full report (PDF)](report/TWIP-Control-Report.pdf)**

**Tools:** MATLAB R2026b, Simulink, Control System Toolbox · **Author:** Maher Alaa Aldeen, M.Sc. Mechatronics, University of Duisburg-Essen

![Two-wheeled inverted pendulum schematic and free-body diagrams](figures/01TWIPSchematicFBD.png)

## Abstract

A two-wheeled inverted pendulum (TWIP) robot is open-loop unstable and has a right-half-plane zero, so it needs feedback to stay upright and to move. This project derives a nonlinear model with the Euler–Lagrange method, including a payload of 0 to 3 kg and a motor torque limit of ±1.5 N·m. Two controllers are designed at the 2 kg nominal load and compared on the nonlinear plant: a cascaded PID (outer position loop, inner pitch loop) and an LQR with a Luenberger observer that reconstructs the velocities from position and pitch. Four tests are used: a 0.5 m step, a payload sweep, recovery from an initial tilt, and a 0.8 N·m torque pulse. The LQR with observer gives much lower overshoot (2.1 % against 28.2 %), about 14 times less control effort and a recovery from a 15° tilt in 2.61 s against about 12.5 s. The cascaded PID rejects the torque pulse far better (20.4 mm against 401 mm peak travel), and a test with full-state feedback shows that the observer, not the LQR gain, is the cause. The report documents the model, both designs, all tests and the limits of the study.

## At a glance

| | |
|---|---|
| Plant | Euler–Lagrange model, 4 states, motor torque limit ±1.5 N·m, payload 0 to 3 kg |
| Open loop | Unstable: poles at ±12.4 rad/s (2 kg), right-half-plane zero at ±5.5 rad/s |
| Controller 1 | Cascaded PID: outer position loop, inner pitch loop, clamping anti-windup |
| Controller 2 | LQR with Q = diag(15, 1, 40, 2), R = 1 and a Luenberger observer (poles −35 to −50 rad/s) |
| Tests | 0.5 m step, payload sweep 0 to 3 kg, initial tilt 5° to 15°, 0.8 N·m torque pulse |
| Report | 28 figures, full MATLAB listings in the appendix |

## Mathematical derivation

The full derivation of the model is in **[matlab/twip_mathematical_derivation.md](matlab/twip_mathematical_derivation.md)**. It starts from the kinematics and the energies of the chassis and the wheels, applies the Euler–Lagrange equations, writes the result in matrix form and ends with the nonlinear state equations and the linearization used for both controllers (report Sections 2 to 4).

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
![Cascaded PID block diagram](figures/05CascadedBlockDiagram.png)

**LQR with Luenberger observer: Simulink model.**
![LQR and observer block diagram](figures/20LQRSetup.png)

**LQR payload sweep, 0 to 3 kg with fixed gains.**
![LQR payload sweep](figures/24LQRPayloadSweep.png)

**Torque pulse, cascaded PID.**
![PID disturbance rejection](figures/19CascadedPIDDisturbanceResult.png)

**Torque pulse, LQR with observer.**
![LQR disturbance rejection](figures/28LQRObserverDisturbanceRejection.png)

All figures of the report are in [`figures/`](figures/).

## Discussion

**Tracking and recovery favour the LQR.** The LQR uses all four states and weights pitch (40) more than position (15), so it damps the motion instead of correcting it late. The closed-loop poles ($-4.49$ and $-1.68 \pm 1.38j$ rad/s, $\omega_n = 2.18$ rad/s, $\zeta = 0.773$) are well damped, which explains the 2.1 % overshoot. The cascaded PID has two loops with different bandwidths that interact, which gives 28.2 % overshoot and a slow, oscillatory recovery of about 12.5 s from a 15° tilt. The LQR also needs far less torque (∫u² dt of 0.0116 against 0.161), so it uses less of the ±1.5 N·m limit.

**Payload.** Both controllers were designed at 2 kg and then tested from 0 to 3 kg without retuning. In the LQR the reference gain is set to $\bar N = k_1$, so the position error at steady state is zero for any payload; only the transient changes. The sweep is the main evidence that a single fixed gain is acceptable over this range, but it is a test of one parameter only.

**The torque pulse reverses the ranking.** A 0.8 N·m pulse at the actuator input gives 20.4 mm and 1.95° for the PID but 401 mm and 25.8° for the LQR with observer. The additional runs in the report isolate the reason:

| Variant of the LQR | Peak travel for the pulse |
|---|---|
| Full-state feedback (no observer) | 19.65 mm (pitch 2.09°) |
| Observer-aware variant | 19.68 mm |
| Observer poles × 2 | 164 mm |
| Observer poles × 4 | 84 mm |
| Observer poles × 8 | 51 mm |
| Original observer (−35 to −50 rad/s) | 401 mm |

The observer is driven by the commanded torque, which does not contain the pulse, so its estimate is wrong while the pulse acts, and the feedback acts on that wrong estimate. The LQR gain itself is not the problem: with full-state feedback it handles the pulse as well as the PID. Faster observer poles reduce the error but a faster observer is more sensitive to noise, which this study does not model.

**Practical meaning.** For a robot that mainly has to track commands and recover from tilts, the LQR with observer is the better choice. If unmeasured torque disturbances are expected (for example from motor faults or a collision), the observer needs to be designed with the disturbance in mind (a faster observer, a disturbance state, or measured velocities).

**Limits of the study.** All results come from simulation without sensor noise, delay, quantization or hardware validation. Each controller has one tuning, the payload is the only parameter variation, and the pulse test uses one pulse at one place. The metrics are computed on one time grid, and the control effort differs by about 3 % when the grid changes, so differences of that size should not be interpreted. See Section 8.6 of the report for the full list.

## Conclusion

A nonlinear TWIP model with payload and torque saturation was derived, linearized and used to design two controllers that both stabilize the unstable plant from 0 to 3 kg. The LQR with Luenberger observer is clearly better for step tracking, tilt recovery and control effort. The cascaded PID is clearly better for an unmeasured torque pulse, and the comparison with full-state feedback shows that the observer is the cause, not the LQR gain. The two controllers are therefore complementary, and the better choice depends on the expected disturbance.

**Future work**
- Add sensor noise, delay and quantization, and re-tune the observer under those conditions.
- Extend the observer with a disturbance state, or use a faster observer with noise filtering.
- Test other payload and parameter variations (inertia, friction, battery voltage) and compare fixed gains with gain scheduling.
- Validate on hardware.

## Repository layout

```
report/     full report as PDF
figures/    all figures of the report
matlab/     derivation (markdown), model functions and test scripts
simulink/   Cascade_Control_PID.slx and LQR_Observer.slx
```

Main files in `matlab/`:

| File | Purpose |
|---|---|
| `twip_mathematical_derivation.md` | Derivation of the equations of motion (Euler–Lagrange) and the linearization |
| `getRobotParams.m` | Parameters and payload-dependent effective values |
| `robotDynamics.m` | Nonlinear state equations |
| `linearizeCentralDiff.m` | Numerical linearization (A and B matrices) |

The remaining scripts initialize the LQR and the observer and run the payload sweep, the pitch recovery and the disturbance tests.

## How to run

1. Open MATLAB and set the current folder to `matlab`.
2. Read `twip_mathematical_derivation.md` for the model, or go straight to the simulation.
3. Open the model in `simulink/` (`Cascade_Control_PID.slx` or `LQR_Observer.slx`), run the initialization script for that controller, then press Run.

The test scripts use the model names `Cascade_Control_PID` and `LQR_Observer` and write results to the MATLAB workspace.

## Licence

Code and report: MIT licence.
