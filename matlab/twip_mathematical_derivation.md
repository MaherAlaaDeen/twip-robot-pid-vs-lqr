# Mathematical Derivation: TWIP Robot Modeling & Control

This document presents the complete analytical and numerical derivation for the 2-DOF planar **Two-Wheeled Inverted Pendulum (TWIP)** robot modeled in this repository, covering first-principles Euler–Lagrange dynamics, equilibrium linearization, open-loop modal analysis, optimal LQR synthesis, Luenberger state-observer design, and closed-loop stability under payload mismatch.

---

## 1. Physical Architecture & Generalized Coordinates

The robot is modeled as a symmetric planar rigid-body system with two identical coaxial drive wheels rolling without slip on a flat horizontal surface:

- **Generalized coordinates:** $q(t) = [x(t),\; \theta(t)]^T \in \mathbb{R}^2$
  - $x(t)$: Horizontal displacement of the wheel axle [$\text{m}$]
  - $\theta(t)$: Chassis pitch angle measured from the upright vertical [$\text{rad}$]
- **Pure rolling constraint:** $x = r\phi \implies \dot{\phi} = \dot{x}/r$, where $\phi$ is the wheel rotation angle and $r$ is the wheel radius.
- **Control input:** $u(t) \in \mathbb{R}$, identical torque command applied to each wheel [$\text{N}\cdot\text{m}$], saturated in simulation at $|u| \le \tau_{\max} = 1.50\text{ N}\cdot\text{m}$.

### Fixed Physical Constants (`getRobotParams.m`)

| Parameter | Symbol | Value | Unit / Formula |
| :--- | :---: | :---: | :--- |
| Base chassis mass | $M_0$ | `1.50` | $\text{kg}$ |
| Base CoM height (from axle) | $l_0$ | `0.15` | $\text{m}$ |
| Payload mounting height | $l_L$ | `0.30` | $\text{m}$ |
| Base chassis inertia (about CoM) | $I_{p0}$ | `0.01125` | $\text{kg}\cdot\text{m}^2$ ($\frac{1}{3}M_0 l_0^2$) |
| Single wheel mass ($\times 2$) | $m_w$ | `0.15` | $\text{kg}$ |
| Wheel radius | $r$ | `0.05` | $\text{m}$ |
| Single wheel inertia ($\times 2$) | $I_w$ | `1.875e-4` | $\text{kg}\cdot\text{m}^2$ ($\frac{1}{2}m_w r^2$) |
| Gravitational acceleration | $g$ | `9.81` | $\text{m/s}^2$ |
| Actuator torque limit | $\tau_{\max}$ | `1.50` | $\text{N}\cdot\text{m}$ (per wheel) |

### Payload-Dependent Effective Properties

For a point payload mass $m_{\text{load}} \in [0, 3]\text{ kg}$ mounted at height $l_L = 0.30\text{ m}$:

$$M = M_0 + m_{\text{load}}, \qquad l = \frac{M_0 l_0 + m_{\text{load}} l_L}{M}$$

$$I_p = I_{p0} + M_0 (l - l_0)^2 + m_{\text{load}} (l_L - l)^2$$

| $m_{\text{load}}$ [kg] | Total $M$ [kg] | CoM $l$ [m] | $I_p$ [kg$\cdot$m$^2$] | $M_{11}$ [kg] | $M_{12}$ [kg$\cdot$m] | $M_{22}$ [kg$\cdot$m$^2$] | $\det(M_0)$ |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `0` | `1.50` | `0.1500` | `0.01125` | `1.95` | `0.225` | `0.045` | `0.03713` |
| `1` | `2.50` | `0.2100` | `0.02475` | `2.95` | `0.525` | `0.135` | `0.12262` |
| `2` *(Nominal)* | `3.50` | `0.2357` | `0.03054` | `3.95` | `0.825` | `0.225` | `0.20812` |
| `3` | `4.50` | `0.2500` | `0.03375` | `4.95` | `1.125` | `0.315` | `0.29363` |

---

## 2. Nonlinear Euler–Lagrange Equations of Motion

### 2.1 Kinematics of the Combined Chassis + Payload CoM

$$x_c = x + l\sin\theta, \qquad y_c = l\cos\theta$$

$$\dot{x}_c = \dot{x} + l\dot{\theta}\cos\theta, \qquad \dot{y}_c = -l\dot{\theta}\sin\theta$$

$$v_c^2 = \dot{x}_c^2 + \dot{y}_c^2 = \dot{x}^2 + 2l\dot{x}\dot{\theta}\cos\theta + l^2\dot{\theta}^2$$

### 2.2 Kinetic Energy, Potential Energy & Lagrangian

- **Wheels (2 identical wheels, translation + rotation):**
  $$T_w = 2\left(\frac{1}{2} m_w \dot{x}^2 + \frac{1}{2} I_w \dot{\phi}^2\right) = \left(m_w + \frac{I_w}{r^2}\right)\dot{x}^2$$
- **Chassis + payload (translation + rotation):**
  $$T_b = \frac{1}{2} M \left(\dot{x}^2 + 2l\dot{x}\dot{\theta}\cos\theta + l^2\dot{\theta}^2\right) + \frac{1}{2} I_p \dot{\theta}^2$$
- **Potential energy (wheel axle as datum):**
  $$V = M g l \cos\theta$$
- **Lagrangian $\mathcal{L} = T_w + T_b - V$:**
  $$\mathcal{L}(q, \dot{q}) = \frac{1}{2} M_{11}\dot{x}^2 + M l \dot{x}\dot{\theta}\cos\theta + \frac{1}{2} M_{22}\dot{\theta}^2 - M g l \cos\theta$$
  where:
  $$M_{11} = M + 2m_w + \frac{2I_w}{r^2}, \qquad M_{22} = I_p + M l^2$$

### 2.3 Euler–Lagrange Equations

Applying $\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} = Q_i$ with generalized non-conservative forces $Q_x = \frac{2}{r}u$ and $Q_\theta = -2u$ (equal and opposite motor reaction torques on the wheels and chassis):

$$\begin{bmatrix} M_{11} & M l \cos\theta \\ M l \cos\theta & M_{22} \end{bmatrix} \begin{bmatrix} \ddot{x} \\ \ddot{\theta} \end{bmatrix} = \begin{bmatrix} \frac{2}{r}u + M l \dot{\theta}^2 \sin\theta \\ -2u + M g l \sin\theta \end{bmatrix}$$

Inverting the $2\times 2$ symmetric inertia matrix gives the explicit nonlinear accelerations used in `robotDynamics.m`:

$$\det(M(\theta)) = M_{11} M_{22} - (M l \cos\theta)^2$$

$$\begin{bmatrix} \ddot{x} \\ \ddot{\theta} \end{bmatrix} = \frac{1}{\det(M(\theta))} \begin{bmatrix} M_{22} & -M l \cos\theta \\ -M l \cos\theta & M_{11} \end{bmatrix} \begin{bmatrix} \frac{2}{r}u + M l \dot{\theta}^2 \sin\theta \\ -2u + M g l \sin\theta \end{bmatrix}$$

---

## 3. State-Space Formulation & Linearization

Define the 4-element state vector:

$$X = \begin{bmatrix} x & \dot{x} & \theta & \dot{\theta} \end{bmatrix}^T \in \mathbb{R}^4$$

Near the unstable upright equilibrium $(X_0 = \mathbf{0},\; u_0 = 0)$, small-angle approximations ($\cos\theta \approx 1$, $\sin\theta \approx \theta$, $\dot{\theta}^2\sin\theta \approx 0$) yield the LTI state-space model:

$$\dot{X} = A X + B u, \qquad y = C X + D u$$

with analytical structure:

$$A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & 0 & a_{23} & 0 \\ 0 & 0 & 0 & 1 \\ 0 & 0 & a_{43} & 0 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ b_2 \\ 0 \\ b_4 \end{bmatrix}, \qquad C = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}, \qquad D = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$$

where $\det M_0 = M_{11} M_{22} - M_{12}^2$, $M_{12} = M l$, and:

$$a_{23} = -\frac{M_{12} M g l}{\det M_0}, \qquad a_{43} = \frac{M_{11} M g l}{\det M_0}$$

$$b_2 = \frac{1}{\det M_0}\left(\frac{2}{r}M_{22} + 2M_{12}\right), \qquad b_4 = \frac{1}{\det M_0}\left(-\frac{2}{r}M_{12} - 2M_{11}\right)$$

In MATLAB (`linearizeCentralDiff.m`), $A$ and $B$ are computed numerically via central finite differences with step $\varepsilon = 10^{-6}$:

$$A_{:,j} \approx \frac{f(X_0 + \varepsilon e_j, u_0) - f(X_0 - \varepsilon e_j, u_0)}{2\varepsilon}, \qquad B \approx \frac{f(X_0, u_0 + \varepsilon) - f(X_0, u_0 - \varepsilon)}{2\varepsilon}$$

### Nominal $2.0\text{ kg}$ Numerical Matrices

$$A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & 0 & -32.0814 & 0 \\ 0 & 0 & 0 & 1 \\ 0 & 0 & 153.6016 & 0 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ 51.1712 \\ 0 \\ -196.5165 \end{bmatrix}$$

---

## 4. Open-Loop Modal Analysis & Structural Properties

### 4.1 Eigenvalues, Doubling Time & Non-Minimum-Phase Zero

From $\det(sI - A) = s^2(s^2 - a_{43}) = 0$, the open-loop poles are $\{0,\; 0,\; +\sqrt{a_{43}},\; -\sqrt{a_{43}}\}$. The position transfer function numerator is:

$$N_x(s) = b_2 s^2 + (a_{23} b_4 - a_{43} b_2)$$

Because $b_2 > 0$ and $a_{23} b_4 - a_{43} b_2 < 0$, the robot is **non-minimum-phase** with a real right-half-plane (RHP) transmission zero at $z = +\sqrt{-(a_{23} b_4 - a_{43} b_2)/b_2}$.

| $m_{\text{load}}$ [kg] | Origin Poles | Unstable Pole $+p$ [rad/s] | Doubling Time $T_d$ [ms] | RHP Zero $+z$ [rad/s] |
| :---: | :---: | :---: | :---: | :---: |
| `0` | `0, 0` | `+10.767` | `64.4` | `+6.264` |
| `1` | `0, 0` | `+11.131` | `62.3` | `+5.652` |
| `2` *(Nominal)* | `0, 0` | `+12.394` | `55.9` | `+5.513` |
| `3` | `0, 0` | `+13.640` | `50.8` | `+5.452` |

### 4.2 Controllability & Observability

- **Controllability:** $\operatorname{rank}([B\;\;AB\;\;A^2B\;\;A^3B]) = 4/4$ (fully controllable across `0–3 kg`).
- **Observability:** $\operatorname{rank}([C^T\;\;(CA)^T\;\;(CA^2)^T\;\;(CA^3)^T]^T) = 4/4$ with $\sigma_{\min}(\mathcal{O}_b) = 1.000$ using only $y = [x,\; \theta]^T$ (no rate gyro required for rank observability).

---

## 5. Optimal LQR State-Feedback Synthesis ($2.0\text{ kg}$ Nominal)

### 5.1 Infinite-Horizon Cost Functional & CARE

The LQR controller minimizes the quadratic trade-off between state regulation error and motor torque:

$$J = \int_0^\infty \left( X^T Q X + u^T R u \right) dt \quad \text{subject to} \quad \dot{X} = A X + B u$$

Using diagonal weights inspired by **Bryson's rule** ($q_i = 1/x_{i,\max}^2$):

$$Q = \operatorname{diag}(15,\; 1,\; 40,\; 2), \qquad R = 1.0$$

The optimal state-feedback gain $K = R^{-1} B^T P$ is obtained from the symmetric positive-definite solution $P = P^T \succ 0$ of the **Continuous-Time Algebraic Riccati Equation (CARE)**:

$$A^T P + P A - P B R^{-1} B^T P + Q = \mathbf{0}$$

Solving numerically at $m_{\text{load}} = 2.0\text{ kg}$ yields:

$$P = \begin{bmatrix} 14.0529 & 6.0828 & 9.3934 & 1.6036 \\ 6.0828 & 4.5119 & 7.1966 & 1.1933 \\ 9.3934 & 7.1966 & 20.7048 & 1.9412 \\ 1.6036 & 1.1933 & 1.9412 & 0.3231 \end{bmatrix}$$

$$K = \begin{bmatrix} -3.8730 & -3.6284 & -13.2129 & -2.4254 \end{bmatrix}$$

*(Analytical cross-check: since $A e_1 = \mathbf{0}$, the $(1,1)$ entry of CARE reduces to $-k_1^2/R + q_1 = 0 \implies |k_1| = \sqrt{15} = 3.872983$ exactly.)*

### 5.2 Closed-Loop Regulator Poles

$$\operatorname{eig}(A - BK) = \{-283.0921,\;\; -4.4928,\;\; -1.6832 + 1.3796j,\;\; -1.6832 - 1.3796j\}\text{ rad/s}$$

The dominant pair ($-1.6832 \pm 1.3796j\text{ rad/s}$) has natural frequency $\omega_n = 2.176\text{ rad/s}$ and damping ratio $\zeta = 0.773$.

### 5.3 Feedforward Reference Precompensator ($\bar{N}$)

To track a constant position step $x_{\text{ref}}$ with zero steady-state error, apply $u = -KX + \bar{N} x_{\text{ref}}$, where:

$$\bar{N} = -\frac{1}{C_x (A - BK)^{-1} B} = \frac{1}{\operatorname{dcgain}(G_{cl,x})} = k_1 = -3.8730$$

Because $u_{ss} = 0$ and $\theta_{ss} = 0$ at any horizontal equilibrium, $\bar{N} = k_1$ makes the control law equivalent to $u = -K(X - X_{\text{ref}})$ with $X_{\text{ref}} = [x_{\text{ref}}, 0, 0, 0]^T$, guaranteeing zero steady-state position error across the entire `0–3 kg` payload sweep without an integrator.

---

## 6. Full-Order Luenberger State Observer

### 6.1 Error Dynamics & Duality

Measuring only $y = [x,\; \theta]^T$, the full-order observer estimates $\hat{X}(t) \in \mathbb{R}^4$ via:

$$\dot{\hat{X}} = A\hat{X} + B u_{\text{sat}} + L(y - C\hat{X}) = (A - L C)\hat{X} + \begin{bmatrix} B & L \end{bmatrix} \begin{bmatrix} u_{\text{sat}} \\ x \\ \theta \end{bmatrix}$$

Subtracting from the nominal plant gives the estimation error dynamics ($e = X - \hat{X}$):

$$\dot{e} = (A - L C) e$$

By duality, $\operatorname{eig}(A - LC) = \operatorname{eig}(A^T - C^T L^T)$. Real, distinct observer poles were placed at:

$$p_{\text{obs}} = \begin{bmatrix} -35 & -40 & -45 & -50 \end{bmatrix}^T\text{ rad/s}$$

yielding error time constants $\tau_{\text{obs}} \in [20.0,\; 28.6]\text{ ms}$—fast relative to the dominant tracking pair ($\operatorname{Re} = -1.68\text{ rad/s}$, $20.8\times\text{–}29.7\times$ faster) while staying well below the fast $-283.1\text{ rad/s}$ pitch-rate mode to avoid excessive noise amplification.

Using MATLAB's `L = place(A', C', obs_poles)'` at $m_{\text{load}} = 2.0\text{ kg}$ yields:

$$L = 10^3 \begin{bmatrix} 0.0849 & 0.0054 \\ 1.7849 & 0.2001 \\ 0.0046 & 0.0851 \\ 0.1926 & 1.9435 \end{bmatrix}$$

*(For two measured outputs, $L$ is not unique; MATLAB's `place` uses the Kautsky–Nichols–Van Dooren algorithm to minimize eigenvector conditioning.)*

### 6.2 Separation Principle & Closed-Loop Coupling Under Mismatch

At the nominal $2.0\text{ kg}$ payload, the 8-state system in $[X^T,\; e^T]^T$ coordinates is block upper-triangular:

$$\begin{bmatrix} \dot{X} \\ \dot{e} \end{bmatrix} = \begin{bmatrix} A - B K & B K \\ \mathbf{0}_{4\times 4} & A - L C \end{bmatrix} \begin{bmatrix} X \\ e \end{bmatrix} + \begin{bmatrix} B \bar{N} \\ \mathbf{0}_{4\times 1} \end{bmatrix} x_{\text{ref}}$$

Hence the closed-loop spectrum is the exact union of $\operatorname{eig}(A - BK)$ and $\operatorname{eig}(A - LC)$.

Under **unmeasured external torque disturbances** $d(t)$ applied to the plant downstream of the observer's $u_{\text{sat}}$ tap, $\dot{e}$ acquires a forcing term $B_m d(t)$, causing transient observer lag until $e(t)$ decays. Under **payload mismatch** $(A_m, B_m \neq A, B)$, controller and observer poles couple in physical $[X^T,\; \hat{X}^T]^T$ coordinates, though the fixed $2.0\text{ kg}$ gains remain asymptotically stable across the entire `0–3 kg` sweep.