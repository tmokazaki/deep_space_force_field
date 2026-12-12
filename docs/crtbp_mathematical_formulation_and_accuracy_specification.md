# Circular Restricted Three-Body Problem (CRTBP) & Gravitational Field
## Mathematical Derivations, Variational Equations, and Accuracy Specification

**Document Version:** 1.1  
**Target System:** High-Precision Browser-Based Astrodynamics & Potential Field Engine  
**Core Implementation:** [`js/crtbp.js`](../js/crtbp.js) (physics, pure functions) · [`index.html`](../index.html) (rendering, UI)
**Verification:** [`tests/crtbp.test.js`](../tests/crtbp.test.js) (VER-01 … VER-07, CRT-01/02, INT-01 … INT-03)

| Version | Changes |
| :---: | :--- |
| 1.0 | Initial formulation |
| 1.1 | Physics moved to `js/crtbp.js`; dynamics now use the exact field (softening for the visual mesh only); Euler integrator replaced by second-order symmetric splitting; corrected benchmark table (§5.1); presets documented (§5.4); automated tests |

---

## 1. Coordinate Frames & Kinematic Reference Systems

```mermaid
flowchart TD
    subgraph Inertial["Inertial Frame: F_I = {X, Y, Z}"]
        Bary["System Barycenter (0, 0, 0)"] -->|Rotation theta = omega * t| Synodic
    end
    subgraph Synodic["Synodic (Rotating) Frame: F_R = {x, y, z}"]
        Bary -->|Distance -mu| M1["Primary Mass M_1 (1 - mu)"]
        Bary -->|Distance 1 - mu| M2["Secondary Mass M_2 (mu)"]
        M1 --- M2
        Bary -->|+x axis| X_Axis["Through M_1 and M_2"]
        Bary -->|+y axis| Y_Axis["Direction of Orbital Motion"]
        Bary -->|+z axis| Z_Axis["Angular Momentum Vector omega_hat"]
    end
```

### 1.1 Non-Dimensional Canonical Normalization
To maximize numerical stability across disparate astrophysical mass domains (from the Earth–Moon system to supermassive binary black holes), the equations of motion are cast in **canonical normalized units**:

| Physical Quantity | Normalization Unit | Canonical Value |
| :--- | :--- | :---: |
| **Distance Unit ($D$)** | Separation between primaries $R = r_1 + r_2$ | $1.0$ |
| **Mass Unit ($M$)** | Total system mass $M_1 + M_2$ | $1.0$ |
| **Time Unit ($\tau$)** | $1/\omega$ where $\omega = \sqrt{\frac{G(M_1 + M_2)}{R^3}}$ | $1.0$ |
| **Gravitational Constant ($G$)** | Normalized universal constant | $1.0$ |
| **Mean Orbital Motion ($\omega$)** | System orbital angular frequency | $1.0 \text{ rad/unit time}$ |
| **Orbital Period ($T_0$)** | $2\pi / \omega$ | $2\pi \approx 6.283185$ |

The sole governing parameter of the system is the **mass ratio $\mu$**:
$$\mu = \frac{M_2}{M_1 + M_2} \in (0, 0.5]$$

The primary masses and their positions along the synodic $x$-axis are:
* Primary $M_1 = 1 - \mu$ located at $\mathbf{r}_{M1} = (-\mu, 0, 0)$
* Secondary $M_2 = \mu$ located at $\mathbf{r}_{M2} = (1 - \mu, 0, 0)$
* Barycenter is located strictly at the origin $\mathbf{O} = (0, 0, 0)$

---

## 2. Derivation of the Synodic Equations of Motion

### 2.1 Coordinate Transformation: Inertial to Rotating Frame
Let $\mathbf{R} = (X, Y, Z)^T$ be the position vector in the inertial frame $\mathcal{F}_I$, and $\mathbf{r} = (x, y, z)^T$ be the position vector in the rotating synodic frame $\mathcal{F}_R$. The transformation is defined by:

$$\mathbf{R}(t) = \mathbf{C}_{I/R}(t) \mathbf{r}(t), \quad \mathbf{C}_{I/R}(t) = \begin{bmatrix} \cos(t) & -\sin(t) & 0 \\ \sin(t) & \cos(t) & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

Differentiating twice with respect to dimensionless time $t$ using the **Transport Theorem**:
$$\left(\frac{d\mathbf{R}}{dt}\right)_I = \left(\frac{d\mathbf{r}}{dt}\right)_R + \boldsymbol{\omega} \times \mathbf{r}$$
$$\left(\frac{d^2\mathbf{R}}{dt^2}\right)_I = \left(\frac{d^2\mathbf{r}}{dt^2}\right)_R + 2\boldsymbol{\omega} \times \left(\frac{d\mathbf{r}}{dt}\right)_R + \boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r})$$

where $\boldsymbol{\omega} = (0, 0, 1)^T$. The kinematic components in the rotating frame are:
$$\boldsymbol{\omega} \times \mathbf{r} = \begin{bmatrix} -y \\ x \\ 0 \end{bmatrix}$$
$$\boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r}) = \begin{bmatrix} -x \\ -y \\ 0 \end{bmatrix} = -\nabla\left(\frac{1}{2}(x^2 + y^2)\right)$$
$$2\boldsymbol{\omega} \times \dot{\mathbf{r}} = \begin{bmatrix} -2\dot{y} \\ 2\dot{x} \\ 0 \end{bmatrix}$$

---

### 2.2 Gravitational Potential & Effective Potential $\Omega(x, y, z)$
Let $r_1$ and $r_2$ denote the Euclidean distances from the infinitesimal test particle $(x, y, z)$ to $M_1$ and $M_2$ respectively:
$$r_1 = \sqrt{(x + \mu)^2 + y^2 + z^2}$$
$$r_2 = \sqrt{(x - 1 + \mu)^2 + y^2 + z^2}$$

The gravitational potential $V_g$ of the two primary bodies is:
$$V_g(x, y, z) = -\frac{1 - \mu}{r_1} - \frac{\mu}{r_2}$$

Combining the centrifugal potential $V_c = -\frac{1}{2}(x^2 + y^2)$ with $V_g$, we define the **Effective Potential $\Omega(x, y, z)$**:
$$\Omega(x, y, z) = \frac{1}{2}(x^2 + y^2) + \frac{1 - \mu}{r_1} + \frac{\mu}{r_2}$$

> **Note on Softened Kernel:** The softened kernel below is used **only for the visual height of the potential surface mesh**, to avoid numerical overflow at the point-mass centers. The particle dynamics, the force vector field and the Lagrange point solver all use the exact field ($\epsilon = 0$), so $\nabla\Omega$ vanishes exactly at the rendered $L_1 \dots L_5$ markers (see `js/crtbp.js`):
> $$r_{1, \epsilon} = \sqrt{(x + \mu)^2 + y^2 + z^2 + \epsilon^2}, \quad r_{2, \epsilon} = \sqrt{(x - 1 + \mu)^2 + y^2 + z^2 + \epsilon^2}$$

---

### 2.3 Synodic Equations of Motion
Equating the inertial gravitational acceleration $\ddot{\mathbf{R}} = -\nabla V_g$ to the transport derivative yields the classic **CRTBP equations of motion**:

$$\begin{aligned}
\ddot{x} - 2\dot{y} &= \frac{\partial \Omega}{\partial x} = x - \frac{(1 - \mu)(x + \mu)}{r_1^3} - \frac{\mu(x - 1 + \mu)}{r_2^3} \\
\ddot{y} + 2\dot{x} &= \frac{\partial \Omega}{\partial y} = y - \frac{(1 - \mu)y}{r_1^3} - \frac{\mu y}{r_2^3} \\
\ddot{z} &= \frac{\partial \Omega}{\partial z} = -\frac{(1 - \mu)z}{r_1^3} - \frac{\mu z}{r_2^3}
\end{aligned}$$

Notice the apparent accelerations:
* **Centrifugal Gradient**: $+\nabla\left(\frac{1}{2}(x^2 + y^2)\right) = (x, y, 0)^T$
* **Coriolis Acceleration**: $\mathbf{a}_{\text{coriolis}} = 2(\dot{\mathbf{r}} \times \boldsymbol{\omega}) = (2\dot{y}, -2\dot{x}, 0)^T$

---

## 3. The Jacobi Integral & Zero-Velocity Surfaces (ZVS)

### 3.1 Derivation & Invariance of $C$
Multiplying the equations of motion by $\dot{x}$, $\dot{y}$, and $\dot{z}$ respectively:
$$\dot{x}\ddot{x} - 2\dot{x}\dot{y} = \dot{x}\frac{\partial \Omega}{\partial x}$$
$$\dot{y}\ddot{y} + 2\dot{x}\dot{y} = \dot{y}\frac{\partial \Omega}{\partial y}$$
$$\dot{z}\ddot{z} = \dot{z}\frac{\partial \Omega}{\partial z}$$

Summing all three equations cancels the Coriolis terms $2\dot{x}\dot{y}$:
$$\dot{x}\ddot{x} + \dot{y}\ddot{y} + \dot{z}\ddot{z} = \frac{\partial \Omega}{\partial x}\dot{x} + \frac{\partial \Omega}{\partial y}\dot{y} + \frac{\partial \Omega}{\partial z}\dot{z} = \frac{d\Omega}{dt}$$

Integrating with respect to time $t$:
$$\frac{1}{2}(\dot{x}^2 + \dot{y}^2 + \dot{z}^2) = \Omega(x, y, z) - \frac{C}{2}$$

where $C$ is the **Jacobi Constant** (or Jacobi Integral of Motion):
$$C = 2\Omega(x, y, z) - v^2 = (x^2 + y^2) + 2\frac{1 - \mu}{r_1} + 2\frac{\mu}{r_2} - (\dot{x}^2 + \dot{y}^2 + \dot{z}^2)$$

Since $C$ is strictly conserved along any true trajectory ($\frac{dC}{dt} = 0$), it constitutes the only known analytical integral of motion in the three-body problem.

---

### 3.2 Zero-Velocity Surfaces (ZVS) & Forbidden Regions
Because kinetic energy is non-negative ($v^2 \ge 0$), motion is physically bounded by the condition:
$$2\Omega(x, y, z) \ge C$$

The boundary $2\Omega(x, y, z) = C$ where $v = 0$ is the **Zero-Velocity Surface (ZVS)**:
* Regions where $2\Omega(x, y, z) < C$ require $v^2 < 0$, which is physically forbidden.
* As energy changes, the topology of the forbidden zones undergoes bifurcations precisely at the values of $C$ corresponding to the five **Lagrange points** ($C_1 > C_2 > C_3 > C_4 = C_5$):

```mermaid
flowchart TD
    C_high["C > C_1: High Energy Barrier"] -->|Bodies Isolated| Iso["M1 and M2 enclosed in separate Roche Lobes"]
    Iso -->|C decreases below C_1| L1_Open["L1 Gateway Opens: Inter-body mass transfer possible"]
    L1_Open -->|C decreases below C_2| L2_Open["L2 Gateway Opens: Escape to deep space possible"]
    L2_Open -->|C decreases below C_3| L3_Open["L3 Neck Opens: Outer realm fully connected"]
    L3_Open -->|C < C_4| Free["C < C_4: All space accessible; Trojan forbidden islands vanish"]
```

---

## 4. Equilibrium Solutions: The Five Lagrange Points ($L_1 \dots L_5$)

At equilibrium in the synodic frame, velocity and acceleration vanish ($\dot{\mathbf{r}} = \mathbf{0}, \ddot{\mathbf{r}} = \mathbf{0}$). This requires:
$$\nabla \Omega(x, y, z) = \mathbf{0}$$

Because $\frac{\partial \Omega}{\partial z} = -\left[\frac{1-\mu}{r_1^3} + \frac{\mu}{r_2^3}\right]z = 0$, all equilibrium points must lie strictly in the orbital plane ($z = 0$).

---

### 4.1 Triangular Equilibrium Points ($L_4, L_5$)
When $y \ne 0$, solving $\frac{\partial \Omega}{\partial y} = y\left[1 - \frac{1-\mu}{r_1^3} - \frac{\mu}{r_2^3}\right] = 0$ requires:
$$1 - \frac{1-\mu}{r_1^3} - \frac{\mu}{r_2^3} = 0$$

Substituting into $\frac{\partial \Omega}{\partial x} = 0$ yields the unique solution:
$$r_1 = 1, \quad r_2 = 1$$

Thus, $M_1$, $M_2$, and the equilibrium point form an **equilateral triangle** with side length equal to the distance between primaries ($D = 1$). Their exact analytical coordinates are:

$$\mathbf{r}_{L4} = \left(\frac{1}{2} - \mu, \quad +\frac{\sqrt{3}}{2}, \quad 0\right)$$
$$\mathbf{r}_{L5} = \left(\frac{1}{2} - \mu, \quad -\frac{\sqrt{3}}{2}, \quad 0\right)$$

#### Linearized Stability (Gascheau's Criterion)
Linearizing the equations of motion around $L_4$ or $L_5$ leads to the characteristic equation:
$$\lambda^4 + \lambda^2 + \frac{27}{4}\mu(1 - \mu) = 0$$

Roots are purely imaginary ($\lambda = \pm i\omega_1, \pm i\omega_2$), implying **spectral stability**, if and only if the discriminant is strictly non-negative:
$$\Delta = 1 - 27\mu(1 - \mu) \ge 0$$

Solving for $\mu$ yields **Routh's Critical Mass Ratio**:
$$\mu < \mu_{\text{Routh}} = \frac{1}{2}\left(1 - \frac{\sqrt{69}}{9}\right) \approx 0.0385208965$$

* For Earth–Moon ($\mu \approx 0.01215 < \mu_{\text{Routh}}$): $L_4$ and $L_5$ are linearly stable (Trojan reservoirs).
* For Equal Binary ($\mu = 0.5 > \mu_{\text{Routh}}$): $L_4$ and $L_5$ are unstable.

---

### 4.2 Collinear Equilibrium Points ($L_1, L_2, L_3$)
Setting $y = 0$ and $z = 0$, the condition reduces to a 1D scalar root-finding problem along the $x$-axis:
$$f(x) = x - \frac{1-\mu}{(x + \mu)^2}\text{sgn}(x + \mu) - \frac{\mu}{(x - 1 + \mu)^2}\text{sgn}(x - 1 + \mu) = 0$$

The three collinear points lie in distinct geometric domains:
1. **$L_1$ (Interior)**: Located between $M_1$ and $M_2$ ($-\mu < x < 1 - \mu$).
2. **$L_2$ (Exterior behind $M_2$)**: Located beyond $M_2$ ($x > 1 - \mu$).
3. **$L_3$ (Exterior behind $M_1$)**: Located beyond $M_1$ ($x < -\mu$).

#### Newton-Raphson High-Precision Solver
The analytical first derivative with respect to $x$ is:
$$f'(x) = 1 + \frac{2(1 - \mu)}{|x + \mu|^3} + \frac{2\mu}{|x - 1 + \mu|^3} > 0 \quad \forall x \notin \{-\mu, 1-\mu\}$$

Because $f'(x) > 0$ strictly, $f(x)$ is monotonically increasing in each sub-domain, guaranteeing quadratic convergence of Newton's method:
$$x_{n+1} = x_n - \frac{f(x_n)}{f'(x_n)}$$

Initial asymptotic approximations based on the Hill radius $\gamma = \left(\frac{\mu}{3}\right)^{1/3}$:
$$x_0^{(L1)} = 1 - \mu - \gamma$$
$$x_0^{(L2)} = 1 - \mu + \gamma$$
$$x_0^{(L3)} = -1 - \frac{5}{12}\mu$$

The engine iterates until the Newton step is below $10^{-14}$ (at most 50 iterations).
For Earth–Moon, $|f(x)| < 10^{-12}$ is reached after **4** iterations for $L_1$ and $L_2$
and **1** iteration for $L_3$, whose asymptotic guess is already very close. The final
residuals are $|\nabla\Omega| \approx 2$–$6\times10^{-16}$ (machine precision, VER-07).

Implementation: `CRTBP.collinearPoints(mu)` returns `{L1, L2, L3}`, and
`CRTBP.lagrangePoints(mu)` returns all five points as `{x, y}`.

---

## 5. Numerical Accuracy & Verification Benchmark

### 5.1 Canonical Benchmark Validation

Engine output of `CRTBP.collinearPoints` (exact field, Newton tolerance $10^{-14}$).
The Earth–Moon values are checked automatically against Szebehely (1967), which uses
$\mu = 0.01215$ (VER-01 … VER-03).

| System | $\mu$ | $L_1$ | $L_2$ | $L_3$ | Reference check |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Earth–Moon** (Szebehely) | $0.01215$ | `0.83691801` | `1.15567991` | `-1.00506240` | Matches 0.8369180073 / 1.1556799131 / −1.0050624018 to $< 10^{-9}$ (VER-01…03) |
| Earth–Moon (DE-era $\mu$) | $0.0121505856$ | `0.83691513` | `1.15568217` | `-1.00506265` | Sensitivity: $\Delta\mu = 5.9\times10^{-7}$ moves $L_1$ by $2.9\times10^{-6}$ |
| **Sun–Earth** | $3.00348\times10^{-6}$ | `0.99002659` | `1.01003412` | `-1.00000125` | $\gamma_1 = 0.0099704$, $\gamma_2 = 0.0100371$ AU, i.e. ≈ 1.49 and 1.50 million km from Earth, consistent with the known Sun–Earth $L_1$/$L_2$ distances |
| Sun–Jupiter | $9.537\times10^{-4}$ | `0.93236975` | `1.06882633` | `-1.00039737` | Hill-radius estimate $\gamma \approx (\mu/3)^{1/3} = 0.0683$ vs. solved 0.0667 / 0.0698 |
| **Equal Binary** | $0.5$ | `0.00000000` | `1.19840614` | `-1.19840614` | Exact symmetry $L_1 = 0$, $L_2 = -L_3$ (VER-06) |
| All | — | $L_4, L_5 = (\tfrac12 - \mu, \pm\tfrac{\sqrt3}{2})$ | | | Unit distance to both primaries, $< 10^{-14}$ (VER-04/05) |

> **Correction (v1.1).** The v1.0 table listed Sun–Earth $L_2 = 1.00997115$, which is
> the mirror image of $L_1$ about $M_2$, not the root of $f(x)$; the correct value is
> $1.01003412$. ($L_2$ lies slightly farther from $M_2$ than $L_1$.) It also labelled
> $\mu = 0.0121505856$ against values that correspond to $\mu = 0.01215$. External
> "JPL reference value" columns, which could not be traced to a source, were replaced
> by checks that can be reproduced.

---

### 5.2 Numerical Propagation: Implemented Integrator and Flight-Grade Alternatives

The test particles integrate the planar state $\mathbf{s} = [x, y, \dot x, \dot y]^T$
under

$$\ddot x = \frac{\partial\Omega}{\partial x} + 2\dot y, \qquad \ddot y = \frac{\partial\Omega}{\partial y} - 2\dot x$$

($z = \dot z = 0$; the particles stay on the potential surface for visualisation).

#### 5.2.1 Implemented: Second-Order Symmetric Splitting (`CRTBP.stepPlanar`)

The vector field is split into three exactly solvable parts:

| Operator | Flow | Exact solution over time $h$ |
| :---: | :--- | :--- |
| $K_h$ (kick) | $\dot{\mathbf{v}} = \nabla\Omega(\mathbf{r})$ | $\mathbf{v} \leftarrow \mathbf{v} + h\,\nabla\Omega(\mathbf{r})$ |
| $R_h$ (Coriolis) | $\dot{\mathbf{v}} = 2(\dot y, -\dot x)$ | rotate $\mathbf{v}$ by angle $-2h$: $\begin{bmatrix}\dot x\\ \dot y\end{bmatrix} \leftarrow \begin{bmatrix}\cos 2h & \sin 2h\\ -\sin 2h & \cos 2h\end{bmatrix}\begin{bmatrix}\dot x\\ \dot y\end{bmatrix}$ |
| $D_h$ (drift) | $\dot{\mathbf{r}} = \mathbf{v}$ | $\mathbf{r} \leftarrow \mathbf{r} + h\,\mathbf{v}$ |

They are composed symmetrically (Strang splitting):

$$\Phi_{\Delta t} = K_{\Delta t/2} \circ R_{\Delta t/2} \circ D_{\Delta t} \circ R_{\Delta t/2} \circ K_{\Delta t/2}$$

Properties:

* **Second order:** global error $\mathcal{O}(\Delta t^2)$. INT-03 measures an error
  ratio of about 4 when $\Delta t$ is halved.
* **Coriolis exactness:** the Coriolis force does no work, and $R_h$ preserves
  $|\mathbf{v}|$ exactly. Explicit Euler instead amplifies $|\mathbf{v}|$ by a factor of
  $\sqrt{1 + 4h^2}$ per step.
* **Bounded Jacobi error:** on a regular Trojan libration orbit ($L_4 + 0.005$,
  $t = 200$, $\Delta t = 0.01$) the maximum $|\Delta C|$ is $6.5\times10^{-8}$, against
  $1.3\times10^{-5}$ for explicit Euler (about 200× smaller). INT-02 requires
  $< 10^{-6}$.
* **Equilibrium preserved:** a particle placed at $L_4$ stays within $10^{-9}$ after
  10,000 steps (INT-01).
* **Chaos caveat:** in chaotic trajectories with close approaches ($< 0.02$ to a
  primary) any fixed-step method loses accuracy. Such particles are re-seeded (below).

#### 5.2.2 Real-Time Stepping in the Renderer

| Quantity | Value |
| :--- | :--- |
| Frame time step | $\Delta t_{\text{frame}} = \min(dt_{\text{wall}}, 0.04) \times \text{flow speed} \times 1.5$ (synodic time units) |
| Sub-steps | $n = \lceil \Delta t_{\text{frame}} / 0.005 \rceil$, each $h = \Delta t_{\text{frame}}/n$: 12 at default speed, 36 at maximum (3×) |
| Re-seeding (capture) | $r_1 < 0.04$, $r_2 < 0.025$, $\sqrt{x^2 + y^2} > 2.2$, or a non-finite state, checked after every sub-step |
| Initial conditions | 35 % near $L_4$/$L_5$ (radius 0.05–0.23), 35 % around the primaries (radius 0.12–0.47), 30 % uniform in $[-1.4, 1.4]^2$; velocity $\mathcal{U}(-0.05, 0.05)$ per component |

The frame-time clamp (0.04 s) prevents a huge step after a tab regains focus, and
fixed sub-steps make the trajectories independent of the display frame rate.

#### 5.2.3 Flight-Grade Alternatives

For mission design (e.g. Gateway near-rectilinear halo orbits, JWST/SOHO halo
station-keeping), high-order adaptive integrators (Runge–Kutta–Fehlberg 7(8),
Dormand–Prince 8(7)) or high-order symplectic schemes are used. They keep the relative
Jacobi error at $|C(t) - C(0)|/|C(0)| \lesssim 10^{-12}$ and handle close approaches
with step-size control or regularisation (Levi-Civita, Kustaanheimo–Stiefel). These
are not needed for the qualitative flow visualisation here.

---

### 5.3 Gravitational Softening ($\epsilon = 0.035$): Visual Mesh Only

The potential **surface mesh** uses a Plummer-softened potential, so that its height
does not diverge at the primaries:

$$\Omega_\epsilon = \tfrac12(x^2 + y^2) + \frac{1-\mu}{\sqrt{r_1^2 + \epsilon^2}} + \frac{\mu}{\sqrt{r_2^2 + \epsilon^2}}$$

The softened gravitational acceleration differs from the point-mass value by

$$\mathbf{g}_{\epsilon}(\mathbf{r}) = -\frac{\mu \mathbf{r}}{(r^2 + \epsilon^2)^{3/2}} \approx \mathbf{g}_{\text{true}}(\mathbf{r}) \left(1 - \frac{3}{2}\frac{\epsilon^2}{r^2} + \mathcal{O}\left(\frac{\epsilon^4}{r^4}\right)\right), \qquad
\delta_{\text{rel}} \approx \frac{3}{2}\left(\frac{\epsilon}{r}\right)^2$$

This is under 1 % for $r \ge 0.15$. However, **a small relative error in each gravity
term is not a small error in the net force near an equilibrium.** At a Lagrange point
the gravity and centrifugal terms cancel exactly, so any perturbation remains as a
non-zero net acceleration. With softening in the dynamics (v1.0),
$|\nabla\Omega_\epsilon|$ at the true Earth–Moon Lagrange points was:

| Point | $\lvert\nabla\Omega_\epsilon\rvert$ (v1.0 dynamics) | $\lvert\nabla\Omega\rvert$ (v1.1, exact) |
| :---: | :---: | :---: |
| $L_1$ | $3.7\times10^{-2}$ | $6\times10^{-16}$ |
| $L_2$ | $2.8\times10^{-2}$ | $6\times10^{-16}$ |
| $L_3$ | $1.9\times10^{-3}$ | $2\times10^{-16}$ |
| $L_4$, $L_5$ | $1.8\times10^{-3}$ | $2\times10^{-16}$ |

So the markers were not equilibria of the simulated flow. Since v1.1:

* **dynamics, force vectors and the Lagrange solver** use the exact field
  (`CRTBP.gradient(x, y, z, mu)` with `eps = 0`);
* **the mesh height** uses `CRTBP.potential(..., CRTBP.VISUAL_SOFTENING)`. Its depth is
  additionally clamped (`computeZElevation`: depth $= \min(1.1,\ 0.16\,s\,(\Omega_\epsilon - 1.5))$,
  where $s$ is the well-depth slider), so the singularities never reach the rendering.

---

### 5.4 System Presets

| Preset | Physical $\mu$ | $\mu$ used | Note |
| :--- | :---: | :---: | :--- |
| Earth–Moon | 0.01215 | 0.01215 | True value |
| Sun–Earth | $3.003\times10^{-6}$ | $1.2012\times10^{-3}$ (×400) | Scaled for visual contrast; at the true $\mu$ the $L_1$/$L_2$ structure (±0.01) would be smaller than a mesh cell |
| Sun–Jupiter | $9.537\times10^{-4}$ | $1.4306\times10^{-2}$ (×15) | Scaled for visual contrast |
| Binary | 0.5 | 0.5 | Equal masses |

The UI shows the scaled value in the μ readout. The $L_4$/$L_5$ stability limit
(Routh, $\mu < 0.03852$) is satisfied by every preset except the equal binary.

---

## 6. Academic References & Literature Citations

1. **Szebehely, V. (1967).** *Theory of Orbits: The Restricted Problem of Three Bodies.* Academic Press, New York.
   *(The definitive foundational treatise establishing the canonical canonical equations, zero-velocity curves, and stability criteria).*
2. **Murray, C. D., & Dermott, S. F. (1999).** *Solar System Dynamics.* Cambridge University Press.
   *(Chapters 3 and 4: Comprehensive derivations of Jacobi's integral, Tisserand's parameter, and Lagrangian equilibrium solutions).*
3. **Koon, W. S., Lo, M. W., Marsden, J. E., & Ross, S. D. (2000).** *Heteroclinic connections between periodic orbits and resonance transitions in celestial mechanics.* Chaos: An Interdisciplinary Journal of Nonlinear Science, 10(2), 427-469.
   *(Establishes invariant manifold dynamics ("Interplanetary Superhighway") connecting $L_1$ and $L_2$ Lyapunov orbits).*
4. **Howell, K. C. (1984).** *Three-dimensional, periodic, 'halo' orbits.* Celestial Mechanics, 32(1), 53-71.
   *(Analytical and numerical construction of 3D Halo orbit families in the vicinity of collinear points).*
5. **Routh, E. J. (1875).** *On Laplace's three particles, with a supplement on the stability of steady motion.* Proceedings of the London Mathematical Society, 1(1), 86-97.
   *(Original mathematical derivation of the $\mu < 0.03852$ stability limit for triangular points $L_4$ and $L_5$).*
