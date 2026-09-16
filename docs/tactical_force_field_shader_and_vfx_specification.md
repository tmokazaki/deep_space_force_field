# Tactical Sci-Fi Force Field & Deflector Shader Specification
## Optical Mechanics, Procedural Lattice Mathematics, and Shader Formulations

**Document Version:** 1.0  
**Target System:** Real-Time WebGL Deflector Force Field & Impact Simulation Engine  
**Core Implementation:** [`deep_space_force_field/index.html`](file:///Users/tomohiko/work/deep_space_force_field/index.html)

---

## 1. Physical & Phenomenological Motivation

```mermaid
flowchart LR
    Threat["Incoming Kinetic / Plasma Projectile"] -->|Hypervelocity Impact| Sheath["Shield Boundary Layer (EM / Plasma Sheath)"]
    Sheath --> Fresnel["Fresnel Edge Glow (Angle of Incidence)"]
    Sheath --> Hex["Hexagonal Magnetic Deflector Lattice"]
    Sheath --> Ripple["Riemannian Wave Propagation (Damped Sine)"]
    Sheath --> Dissipation["Energy Absorption & Degradation"]
```

While stylized for interactive visual media, tactical force fields in aerospace and science fiction are grounded in real-world plasma physics and electrodynamics:

### 1.1 Plasma Sheaths & Magnetic Deflection
* **Lorentz Force Deflection**: A charged particle beam or ionized cosmic ray stream of velocity $\mathbf{v}$ and charge $q$ encountering magnetic flux density $\mathbf{B}$ experiences the Lorentz acceleration:
  $$\mathbf{F} = q(\mathbf{E} + \mathbf{v} \times \mathbf{B})$$
  This deflects incoming solar proton events (SPEs) and cosmic rays away from the spacecraft hull, mirroring Earth's Van Allen radiation belts.
* **Plasma Frequency Reflection**: When radiation encounters an ionized plasma sheath, electromagnetic waves below the **plasma cutoff frequency** $\omega_p$ cannot propagate through the medium and undergo total reflection:
  $$\omega_p = \sqrt{\frac{n_e e^2}{m_e \varepsilon_0}}$$
  where $n_e$ is electron density, $e$ is elementary charge, and $m_e$ is electron rest mass.

---

## 2. GLSL Shader Architecture & Mathematical Formulations

The force field envelope is rendered using a custom WebGL GLSL `ShaderMaterial` running simultaneously on millions of fragments at 60 FPS.

```mermaid
flowchart TD
    Frag["Fragment Input: Normal N, ViewVector V, WorldPos P"] --> FresnelCalc["1. Fresnel View Factor: (1 - N.V)^p"]
    Frag --> HexCalc["2. Procedural Hex Lattice: Modulo Voronoi"]
    Frag --> WaveCalc["3. Concentric Impact Waves: Sum over 8 hit coordinates"]
    FresnelCalc --> Composite["Additive Blending & Energy Shading"]
    HexCalc --> Composite
    WaveCalc --> Composite
    Composite --> RGBA["gl_FragColor = vec4(E_glow, Alpha * Integrity)"]
```

---

### 2.1 View-Dependent Fresnel Edge Luminescence
In physical optics, reflection and transmission at an interface are governed by the **Fresnel Equations**. In computer graphics, **Schlick's Approximation (1994)** provides an efficient approximation parameterized by the angle between the surface normal $\mathbf{N}$ and the camera view vector $\mathbf{V}$:

$$\cos\theta = \mathbf{N} \cdot \mathbf{V} = \frac{\mathbf{N} \cdot (\mathbf{C} - \mathbf{P})}{\|\mathbf{N}\| \|\mathbf{C} - \mathbf{P}\|}$$

The optical transmittance $\alpha_{\text{fresnel}}$ scales non-linearly with viewing angle:
$$\alpha_{\text{fresnel}} = \left(1 - \max(0, \mathbf{N} \cdot \mathbf{V})\right)^{p}$$

where $p$ is the user-adjustable **Fresnel Power Exponent** ($p \in [1.0, 5.0]$):
* **Center of Mesh ($\mathbf{N} \parallel \mathbf{V}$, $\mathbf{N} \cdot \mathbf{V} \approx 1$)**: $\alpha_{\text{fresnel}} \rightarrow 0$ (transparent; spacecraft interior remains visible).
* **Glancing Silhouette Rim ($\mathbf{N} \perp \mathbf{V}$, $\mathbf{N} \cdot \mathbf{V} \approx 0$)**: $\alpha_{\text{fresnel}} \rightarrow 1$ (vivid emissive rim glow).

---

### 2.2 Procedural Hexagonal Tiling (Textureless Voronoi Lattice)
Rather than sampling high-resolution 2D textures (which induce texture stretching, pole pinching, and memory bandwidth overhead), the hexagonal energy matrix is generated **analytically in procedural shader space**.

A regular hexagonal lattice in $2\text{D}$ has basis vectors forming an equilateral triangular grid:
$$\mathbf{r} = (1.0, \quad \sqrt{3}) \approx (1.0, \quad 1.7320508)$$
$$\mathbf{h} = \frac{1}{2}\mathbf{r} = (0.5, \quad 0.8660254)$$

For any coordinate $\mathbf{p} = \text{scale} \cdot \mathbf{uv}$:
1. Compute the two nearest candidate lattice grid centers:
   $$\mathbf{a} = \mathbf{p} \pmod{\mathbf{r}} - \mathbf{h}$$
   $$\mathbf{b} = (\mathbf{p} - \mathbf{h}) \pmod{\mathbf{r}} - \mathbf{h}$$
2. Select the closest centroid in Euclidean space:
   $$\mathbf{g} = \begin{cases} \mathbf{a}, & \text{if } \|\mathbf{a}\|^2 < \|\mathbf{b}\|^2 \\ \mathbf{b}, & \text{otherwise} \end{cases}$$
3. Compute the hexagonal boundary distance metric:
   $$d(\mathbf{g}) = \max\left(|\mathbf{g}_x| \cdot 1.5 + |\mathbf{g}_y| \cdot \frac{\sqrt{3}}{2}, \quad |\mathbf{g}_y| \cdot \sqrt{3}\right)$$
4. Anti-aliased line rendering is achieved via smoothstep:
   $$\text{edge} = 1.0 - \text{smoothstep}(0.01, 0.06, 0.5 - d(\mathbf{g}))$$

This formulation executes in constant time $\mathcal{O}(1)$ without conditional branches or texture lookups.

---

### 2.3 Dynamic Multi-Impact Shockwaves
When an incoming projectile strikes the force field at surface coordinate $\mathbf{X}_i = (x_i, y_i, z_i)$ and time $t_{0, i}$, energy propagates across the surface as a **damped circular elastic wave**.

The perturbation amplitude $\Delta_i(\mathbf{P}, t)$ at world coordinate $\mathbf{P}$ and current time $t$ is modeled as:
$$\Delta_i(\mathbf{P}, t) = \sin(k \cdot d_i - \omega \cdot \Delta t_i) \cdot \exp(-\lambda \cdot |d_i - c \cdot \Delta t_i|) \cdot \exp(-\gamma \cdot \Delta t_i) \cdot \mathcal{H}(\Delta t_i)$$

where:
* $d_i = \|\mathbf{P} - \mathbf{X}_i\|$ is the Euclidean chord distance across the shield shell.
* $\Delta t_i = t - t_{0, i}$ is the elapsed time since collision.
* $k = \frac{2\pi}{\Lambda}$ is the spatial wavenumber ($\Lambda \approx 0.28\text{ units}$).
* $\omega$ is the wave angular frequency.
* $c = \frac{\omega}{k} \approx 1.8\text{ units/s}$ is the radial shock propagation speed.
* $\lambda = 5.0$ is the spatial wave packet localization envelope.
* $\gamma = 2.2\text{ s}^{-1}$ is the temporal exponential damping factor.
* $\mathcal{H}(\Delta t_i)$ is the Heaviside step function ensuring causality ($0$ for $t < t_{0, i}$).

The total wave intensity from all $M = 8$ concurrent impacts is summed:
$$\Delta_{\text{total}}(\mathbf{P}, t) = \sum_{i=1}^M \text{clamp}\left(\Delta_i(\mathbf{P}, t), 0.0, 2.5\right)$$

---

### 2.4 Energy Degradation & Color Modulation
The shield integrity scalar $I \in [0.0, 1.0]$ dynamically drives both the alpha channel and the emission color spectrum $\mathbf{C}(I)$:

$$\mathbf{C}(I) = \begin{cases} 
\mathbf{C}_{\text{nominal}}, & I \ge 0.60 \quad (\text{Optimal Blue/Cyan}) \\
(1 - u)\mathbf{C}_{\text{nominal}} + u \mathbf{C}_{\text{warn}}, & 0.30 \le I < 0.60 \quad (\text{Transition to Amber}, u = \frac{0.60 - I}{0.30}) \\
(1 - w)\mathbf{C}_{\text{warn}} + w \mathbf{C}_{\text{crit}}, & I < 0.30 \quad (\text{Transition to Crimson Red}, w = \frac{0.30 - I}{0.30})
\end{cases}$$

The final fragment color output combines additive luminescence:
$$\mathbf{C}_{\text{final}} = \mathbf{C}(I) + \mathbf{C}_{\text{highlight}}\left(\Delta_{\text{total}} \cdot 0.7 + \alpha_{\text{fresnel}} \cdot 0.3\right)$$
$$\text{Alpha} = \text{clamp}\left(\alpha_{\text{fresnel}} \cdot 0.75 + \text{edge} \cdot 0.28 + \text{scan} \cdot 0.35 + \Delta_{\text{total}} \cdot 0.85, \quad 0.0, \quad 0.98\right) \cdot I$$

---

## 3. Web Audio API Procedural Sound Synthesis

To maintain 100% offline self-containment without loading MP3 or WAV media files, sound effects are generated algorithmically using the **Web Audio API**:

```mermaid
flowchart LR
    subgraph Laser["Laser Blast Synthesis"]
        Osc1["Sawtooth Oscillator (880 Hz to 80 Hz ramp)"] --> Gain1["Exponential Gain Decay (0.28s)"] --> Out["Audio Destination"]
    end
    subgraph Impact["Shield Impact Boom Synthesis"]
        Noise["White Noise Buffer (0.25s)"] --> BPF["Bandpass Filter (1400 Hz to 320 Hz, Q=4.0)"] --> Gain2["Decay"] --> Out
        Sub["Sine Sub-bass (180 Hz to 45 Hz)"] --> Gain3["Decay"] --> Out
    end
```

* **Laser Discharge**: Exponential frequency chirp from $880\text{ Hz}$ down to $80\text{ Hz}$ across $0.28\text{ s}$ via a sawtooth wave.
* **Resonant Impact Boom**: Synthesized by convoluting pseudo-random Gaussian white noise through a sweeping second-order bandpass filter ($Q = 4.0$, center frequency modulated from $1.4\text{ kHz}$ to $320\text{ Hz}$) paired with a sub-bass sine oscillator ($180\text{ Hz} \rightarrow 45\text{ Hz}$).

---

## 4. Graphics & VFX References

1. **Schlick, C. (1994).** *An Inexpensive BRDF Model for Physically-based Rendering.* Computer Graphics Forum, 13(3), 233-246.
   *(Original formulation of the $(1 - \cos\theta)^5$ approximation for Fresnel reflectance).*
2. **Worley, S. (1996).** *A Cellular Texture Basis Function.* Proceedings of the 23rd annual conference on Computer graphics and interactive techniques (SIGGRAPH '96), 291-294.
   *(Foundation of procedural Voronoi and cellular lattice mathematics).*
3. **Akenine-Möller, T., Haines, E., & Hoffman, N. (2018).** *Real-Time Rendering (4th Edition).* A K Peters/CRC Press.
   *(Chapters 5 and 14: Surface shading, Fresnel reflection, and volumetric special effects).*
4. **Ebert, D. S., Musgrave, F. K., Peachey, D., Perlin, K., & Worley, S. (2003).** *Texturing & Modeling: A Procedural Approach.* Morgan Kaufmann.
   *(Procedural noise, coordinate transformations, and texture-free GPU shading).*
