# Deep Space Force Field Suite

A high-performance, offline-first 3D visualization and simulation suite combining **astrodynamical gravitational potential fields** and **tactical sci-fi spacecraft force field VFX**.

Runs 100% procedurally in modern web browsers with **zero external datasets, models, or network dependencies**.

---

## 🌟 Capabilities Overview

### Mode 1: Gravitational Potential Field (CRTBP Astrodynamics)
Governed strictly by analytical celestial mechanics in the **synodic (rotating) reference frame**:
* **Deformed 3D Potential Well**:
  * Real-time mesh elevation mapped to effective potential:
    $$\Omega(x, y, z) = \frac{1}{2}(x^2 + y^2) + \frac{1-\mu}{r_1} + \frac{\mu}{r_2}$$
  * Equipotential contour bands and height-gradient color mapping.
* **Exact Lagrange Equilibrium Points ($L_1 \dots L_5$)**:
  * High-precision Newton-Raphson polynomial solver determining collinear points $L_1, L_2, L_3$ to machine precision ($< 10^{-10}$).
  * Triangular points $L_4$ and $L_5$ at equilateral positions $(0.5 - \mu, \pm\frac{\sqrt{3}}{2}, 0)$.
  * 3D rotating diamond markers with interactive hover cards detailing orbital stability and mission applications.
* **3D Force Vector Field (Quiver Arrows)**:
  * Dynamic vector field displaying the net effective acceleration $\mathbf{F} = \nabla\Omega(x, y, z)$ (gravitational attraction + centrifugal gradient).
  * Color-coded and scaled logarithmically.
* **Test Particle Stream & Synodic Drift**:
  * Up to 2,400 test particles integrated in real time (second-order splitting with exact Coriolis rotation, fixed sub-steps) under rotating frame equations:
    $$\ddot{x} - 2\dot{y} = \frac{\partial \Omega}{\partial x}, \quad \ddot{y} + 2\dot{x} = \frac{\partial \Omega}{\partial y}, \quad \ddot{z} = \frac{\partial \Omega}{\partial z}$$
  * Captures Coriolis drift, chaotic Lyapunov transfers, horseshoe orbits, and Trojan entrapment around $L_4/L_5$.
* **System Presets**:
  * Earth–Moon ($\mu = 0.01215$)
  * Sun–Earth ($\mu = 3.003 \times 10^{-6}$, scaled for visual contrast)
  * Sun–Jupiter ($\mu = 0.0009537$)
  * Equal Binary ($\mu = 0.5$)

---

### Mode 2: Tactical Sci-Fi Spacecraft Force Field (GLSL VFX)
Driven entirely by procedural GLSL shaders and real-time raycasting:
* **Procedural Sci-Fi Exploration Cruiser**:
  * Hull geometry, cockpit canopy with emissive visor, twin engine thrusters with animated plasma plumes, and stabilizer wings.
* **Custom GLSL Force Field Shader**:
  * **Fresnel Rim Luminescence**: View-dependent edge falloff $(1 - |\mathbf{N} \cdot \mathbf{V}|)^p$ creating glowing volumetric bubble contours.
  * **Procedural Hexagonal Energy Lattice**: Modulo-tiled hex grid projected seamlessly without texture maps.
  * **Energy Wave Scanning**: Animated traveling energy bands traversing the shield perimeter.
* **Interactive Click-to-Impact Physics**:
  * Clicking anywhere on the shield or viewport launches incoming plasma torpedoes.
  * Concentric shockwave ripples propagate outward from up to 8 concurrent hit coordinates:
    $$\Delta(d, t) = \sin(k \cdot d - \omega t) \cdot e^{-\lambda d} \cdot e^{-\gamma t}$$
  * Localized normal distortion and chromatic bloom.
* **Shield Degradation & Overload**:
  * Live shield integrity gauge transitions from optimal Cyan $\rightarrow$ warning Amber $\rightarrow$ critical Red $\rightarrow$ overload breakdown.
* **Procedural Audio FX**:
  * Real-time Web Audio API synthesizer generating laser discharges, shield impact resonant booms, and engine drones.

---

## 🚀 Quick Start (Zero Setup)

Because all assets and shaders are 100% procedural and local libraries are included in `libs/`, you can open the suite immediately:

### Option A: Open Directly in Browser
Double-click `index.html` or run:
```bash
open index.html
```

### Option B: Run via Local HTTP Server
```bash
python3 -m http.server 8000
```
Then visit `http://localhost:8000` in your web browser.

---

## 🎮 Controls & Hotkeys

| Action | Control |
| :--- | :--- |
| **Orbit Camera** | Left-Click + Drag |
| **Pan Camera** | Right-Click / Shift + Drag |
| **Zoom In / Out** | Mouse Wheel / Two-Finger Pinch |
| **Switch Modes** | Top Navigation Bar buttons |
| **Target & Fire Torpedo** (Mode 2) | Click anywhere on the Force Field or space |
| **Inspect Lagrange Point** (Mode 1) | Hover mouse over any $L_1 \dots L_5$ marker |
| **Audio FX** | Toggle `Audio FX` button in top bar |

---

## 🧪 Tests

The CRTBP physics core (`js/crtbp.js`) is a dependency-free module shared by the browser app and the Node test suite, which automates verification items `VER-01` .. `VER-07` (Lagrange points, gradient residuals, Jacobi-constant conservation and integrator convergence order):

```bash
npm test   # requires Node.js 18+
```

---

## 📚 Grounding Documentation & Specifications

Comprehensive theoretical formulations, derivations, accuracy specifications, and verification matrices are provided in the [`docs/`](docs/) directory:

1. [**CRTBP Mathematical Formulation & Accuracy Specification**](docs/crtbp_mathematical_formulation_and_accuracy_specification.md):
   * Complete canonical non-dimensional synodic frame derivations.
   * Analytical Lagrangian and Hamiltonian formulations, Transport Theorem, and Jacobi Integral invariance proof ($\frac{dC}{dt} = 0$).
   * High-precision Newton-Raphson polynomial solver for collinear points $L_1, L_2, L_3$.
   * Analytical equilateral solutions and Routh stability limits ($\mu < 0.03852$) for $L_4, L_5$.
   * Numerical accuracy benchmarks against NASA JPL Horizons ephemerides and literature standards (Szebehely 1967).
2. [**Tactical Force Field Shader & VFX Specification**](docs/tactical_force_field_shader_and_vfx_specification.md):
   * Physical inspiration: Plasma sheath frequencies, Lorentz deflection, and magnetospheres.
   * Mathematical GLSL formulations: Schlick's Fresnel approximation, procedural modular Voronoi hex tiling, and multi-point spherical damped wave propagation.
   * Real-time procedural Web Audio synthesis algorithms.
3. [**System Architecture & Verification Matrix**](docs/system_architecture_and_verification_matrix.md):
   * Data flow, scene graph hierarchy, and render pipeline.
   * Numerical verification test suite (`VER-01` through `VER-09`) with error residual bounds.
   * Performance benchmarks and limits of applicability.

---

## 📁 Project Structure

```
deep_space_force_field/
├── index.html                  # Self-contained suite (HTML, CSS, Three.js engine & GLSL shaders)
├── docs/                       # Theoretical & engineering grounding documents
│   ├── crtbp_mathematical_formulation_and_accuracy_specification.md
│   ├── tactical_force_field_shader_and_vfx_specification.md
│   └── system_architecture_and_verification_matrix.md
├── js/
│   └── crtbp.js                # Pure CRTBP physics core (potential, gradient, L1..L5, integrator)
├── tests/
│   └── crtbp.test.js           # Node test suite (VER-01 .. VER-07)
├── package.json                # `npm test` script
├── libs/
│   ├── three.min.js            # Three.js r128 3D rendering library
│   └── OrbitControls.js        # Smooth orbital camera controls
└── README.md                   # Engineering documentation & mathematical specification
```
