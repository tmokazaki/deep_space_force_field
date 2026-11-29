# Deep Space Force Field Suite

A high-performance, offline-first 3D visualization and simulation suite combining **astrodynamical gravitational potential fields** and **tactical sci-fi spacecraft force field VFX**.

Runs entirely in modern web browsers with **no network dependencies**: Modes 1 and 2 are 100% procedural, and Mode 3 uses a bundled, offline star catalog (Hipparcos-derived, BSD-3).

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
  * Sun–Earth ($\mu = 3.003 \times 10^{-6}$, scaled ×400 in the app for visual contrast)
  * Sun–Jupiter ($\mu = 0.0009537$, scaled ×15 in the app)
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

### Mode 3: Star Tracker Simulation (Lost-in-Space and Tracking Attitude Determination)
Full spacecraft star tracker pipeline on the real sky (5,044 Hipparcos stars, $V \le 6$):
* **Synthetic Sensor Frames**: 1024×1024 detector, pinhole optics, pixel-integrated Gaussian PSF, shot/read noise, saturation and hot pixels, shown with north/east compass and labelled stars.
* **Centroiding**: Robust background estimation, hot-pixel suppression, blob labelling and sub-pixel centroids (median error < 0.1 px).
* **Star Identification**: Triangle pattern matching against a k-vector style pair database with handedness check, verified against the full field (mirror fields rejected).
* **Motion Blur**: Body angular rate (0–10°/s, cross-boresight or roll) smears stars into streaks during the exposure; streak length measured from blob moments, broken streak fragments rejected.
* **Tracking Mode (ROI)**: After acquisition, star positions are predicted from the previous solution and the gyro rate and measured in small windows around the predicted streaks, with automatic fallback to lost-in-space. Keeps ≥ 98 % availability up to 10°/s, where lost-in-space drops to 23 %.
* **Attitude Estimation**: Weighted Davenport q-method (per-star centroid σ) with outlier rejection and a calibrated attitude covariance (predicted 1σ); true vs. estimated attitude, cross-boresight / roll errors in arcseconds.
* **3D View & Analysis**: Spacecraft with tracker FOV pyramid on the celestial sphere, identified stars and ROI windows highlighted, closed-loop auto slew & track, and a 100-attitude Monte Carlo campaign comparing lost-in-space and tracking (100 % success, ~0.44″ cross-boresight at rest with default settings).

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
| **Point the Star Tracker** (Mode 3) | RA / Dec / Roll sliders or target buttons; capture runs on release |
| **Slew / Track** (Mode 3) | Angular Rate slider + axis, Tracking Mode toggle, Auto Slew & Track |
| **Audio FX** | Toggle `Audio FX` button in top bar |

---

## 🧪 Tests

The CRTBP physics core (`js/crtbp.js`) and the star tracker core (`js/startracker.js`) are dependency-free modules shared by the browser app and the Node test suite. The suite runs 27 automated tests (about 30 s): `VER-01` .. `VER-07`, `CRT-01/02` and `INT-01` .. `INT-03` for the CRTBP (Lagrange points, gradient residuals, Jacobi-constant conservation, integrator convergence order), and `ST-01` .. `ST-18` for the star tracker (frames, camera model, centroiding, hot pixels, q-method, lost-in-space accuracy, mirror/blend/edge rejection, sparse-sky safety, attitude kinematics, streak centroids, tracking mode, closed-loop tracking, covariance consistency). GitHub Actions runs the suite on Node 18 and 22 for every pull request. Test IDs match the verification matrices in `docs/`:

```bash
npm test   # requires Node.js 18+
```

The star tracker accuracy tables in the documentation can be reproduced with:

```bash
node tools/benchmark_star_tracker.js 100 12345   # trials, seed
```

---

## 📚 Grounding Documentation & Specifications

Comprehensive theoretical formulations, derivations, accuracy specifications, and verification matrices are provided in the [`docs/`](docs/) directory:

1. [**CRTBP Mathematical Formulation & Accuracy Specification**](docs/crtbp_mathematical_formulation_and_accuracy_specification.md):
   * Complete canonical non-dimensional synodic frame derivations.
   * Analytical Lagrangian and Hamiltonian formulations, Transport Theorem, and Jacobi Integral invariance proof ($\frac{dC}{dt} = 0$).
   * High-precision Newton-Raphson polynomial solver for collinear points $L_1, L_2, L_3$.
   * Analytical equilateral solutions and Routh stability limits ($\mu < 0.03852$) for $L_4, L_5$.
   * Reproducible benchmark checks (Szebehely 1967 Earth–Moon values, Sun–Earth $L_1$/$L_2$ distances), softening analysis, integrator design and real-time stepping, system presets.
2. [**Tactical Force Field Shader & VFX Specification**](docs/tactical_force_field_shader_and_vfx_specification.md):
   * Physical inspiration: Plasma sheath frequencies, Lorentz deflection, and magnetospheres.
   * Mathematical GLSL formulations: Schlick's Fresnel approximation, procedural modular Voronoi hex tiling, and multi-point spherical damped wave propagation.
   * Real-time procedural Web Audio synthesis algorithms.
3. [**Star Tracker Simulation Specification**](docs/star_tracker_simulation_specification.md):
   * Reference frames and real-sky image orientation, Hipparcos catalog provenance and format.
   * Sensor model (pinhole geometry, photometry, pixel-integrated PSF, noise, saturation, hot pixels).
   * Detection and centroiding (robust background, hot-pixel suppression, edge exclusion) with measured accuracy vs magnitude.
   * k-vector pair database, triangle identification with handedness check, chance-coincidence analysis.
   * Davenport q-method, subset-consistency outlier rejection, accuracy theory (pointing vs roll) checked against measurement.
   * Motion blur, ROI tracking mode, weighted solution and calibrated covariance.
   * Parameter sweeps (FOV, catalog limit, exposure, read noise, hot pixels), angular-rate sweep (lost-in-space vs tracking), covariance consistency, failure modes, UI guide, API reference, test matrix and roadmap.
4. [**System Architecture & Verification Matrix**](docs/system_architecture_and_verification_matrix.md):
   * Data flow, scene graph hierarchy, and render pipeline.
   * Module structure and load order, frame loop, mode switching.
   * Verification matrix mapping every automated test ID (`VER`, `CRT`, `INT`, `ST`) and the manual checks.
   * Measured star tracker performance.
   * Performance benchmarks and limits of applicability.

---

## 📁 Project Structure

```
deep_space_force_field/
├── index.html                  # Self-contained suite (HTML, CSS, Three.js engine & GLSL shaders)
├── docs/                       # Theoretical & engineering grounding documents
│   ├── crtbp_mathematical_formulation_and_accuracy_specification.md
│   ├── tactical_force_field_shader_and_vfx_specification.md
│   ├── system_architecture_and_verification_matrix.md
│   └── star_tracker_simulation_specification.md
├── js/
│   ├── crtbp.js                # Pure CRTBP physics core (potential, gradient, L1..L5, integrator)
│   ├── startracker.js          # Pure star tracker core (imaging, centroiding, ID, q-method)
│   ├── star_catalog.js         # 5,044 Hipparcos stars V <= 6 (generated, BSD-3 source data)
│   └── mode_tracker.js         # Mode 3 scene, sensor display and controls
├── tools/
│   ├── build_star_catalog.js   # Regenerates js/star_catalog.js from d3-celestial data
│   └── benchmark_star_tracker.js # Seeded Monte Carlo benchmark (numbers quoted in docs)
├── tests/
│   ├── crtbp.test.js           # CRTBP tests (VER-01 .. VER-07, CRT, INT)
│   └── startracker.test.js     # Star tracker tests (ST-01 .. ST-12)
├── package.json                # `npm test` script
├── libs/
│   ├── LICENSE-d3-celestial.txt # License of the star catalog source data
│   ├── three.min.js            # Three.js r128 3D rendering library
│   └── OrbitControls.js        # Smooth orbital camera controls
└── README.md                   # Engineering documentation & mathematical specification
```
