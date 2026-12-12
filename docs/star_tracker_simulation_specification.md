# Star Tracker Simulation Specification
## Lost-in-Space and Tracking Attitude Determination: Sensor Model, Motion Blur, Image Processing, Star Identification and Verification

**Document Version:** 2.1
**Target System:** Mode 3 of the Deep Space Force Field Suite
**Core Implementation:**
[`js/startracker.js`](../js/startracker.js) (algorithms, pure functions) ·
[`js/mode_tracker.js`](../js/mode_tracker.js) (3D scene, sensor display, controls) ·
[`js/star_catalog.js`](../js/star_catalog.js) (catalog data)
**Verification:** [`tests/startracker.test.js`](../tests/startracker.test.js) (ST-01 … ST-18) ·
[`tools/benchmark_star_tracker.js`](../tools/benchmark_star_tracker.js) (all measured numbers in this document)

| Version | Changes |
| :---: | :--- |
| 2.0 | Static lost-in-space pipeline: sensor model, centroiding, pair database, triangle identification, q-method, outlier rejection, benchmark |
| 2.1 | Motion blur (§5.6); per-star centroid uncertainty, streak length from blob moments and streak-fragment rejection (§6); weighted q-method and attitude covariance (§8); **tracking mode** with region-of-interest centroiding (§7.6); rate sweep and covariance-consistency results (§10.5–10.6); ST-13 … ST-18 |

---

## Table of Contents

1. [Purpose and Scope](#1-purpose-and-scope)
2. [System Overview](#2-system-overview)
3. [Reference Frames and Conventions](#3-reference-frames-and-conventions)
4. [Star Catalog](#4-star-catalog)
5. [Sensor Model and Image Synthesis](#5-sensor-model-and-image-synthesis)
6. [Image Processing: Detection and Centroiding](#6-image-processing-detection-and-centroiding)
7. [Star Identification (Lost-in-Space and Tracking)](#7-star-identification-lost-in-space-and-tracking)
8. [Attitude Determination](#8-attitude-determination)
9. [Error Metrics and Accuracy Theory](#9-error-metrics-and-accuracy-theory)
10. [Measured Performance](#10-measured-performance)
11. [Failure Modes and Safeguards](#11-failure-modes-and-safeguards)
12. [User Guide (Mode 3 UI)](#12-user-guide-mode-3-ui)
13. [API Reference](#13-api-reference)
14. [Verification](#14-verification)
15. [Limitations and Roadmap](#15-limitations-and-roadmap)
16. [References](#16-references)

---

## 1. Purpose and Scope

A **star tracker** is a spacecraft attitude sensor. It photographs the sky, recognises the
stars in the image by comparing their geometric pattern with an onboard catalog, and
computes the camera's orientation relative to the inertial frame to arcsecond accuracy.
It is the most accurate absolute attitude sensor flown, and is used on almost every
modern spacecraft, from CubeSats to space telescopes.

This module simulates the complete **lost-in-space** chain. "Lost-in-space" means the
attitude is solved with **no prior knowledge**, as after launch, safe mode or a
processor reset:

```
true attitude ──► synthetic sensor frame ──► centroids ──► star identities ──► estimated attitude
      ▲                                                                              │
      └──────────────────────── error (arcsec) = compare ◄───────────────────────────┘
```

Because the true attitude used to render the frame is known exactly, every stage can be
evaluated quantitatively: detection completeness, centroid error, identification
correctness and attitude error.

Once the attitude is known, a real tracker switches to **tracking mode**. It predicts
where each star will appear from the previous solution and the gyro rate, and measures
only small windows around those predictions. This is faster, and it keeps working at
angular rates where motion blur defeats lost-in-space identification. Both modes are
simulated here:

```
            ┌──────────── no prior / track lost ────────────┐
            ▼                                               │
   LOST-IN-SPACE (triangles) ──ok──► attitude ──► gyro propagation ──► TRACKING (ROI windows)
            ▲                                                              │
            └─────────────────────────── fail ◄────────────────────────────┘
```

**In scope (this version):**
* ideal pinhole optics; realistic photometry, noise, saturation and hot pixels;
* **motion blur** from a constant body rate during the exposure;
* robust centroiding with per-star uncertainty;
* triangle-based identification with full-field verification;
* **tracking mode** with region-of-interest (ROI) centroiding;
* weighted Davenport q-method with outlier rejection and **covariance**;
* Monte Carlo and angular-rate sweeps.

**Out of scope:** optical distortion, stray light, aberration or proper-motion
corrections, and a filtered (Kalman) time-series estimate. See
[§15](#15-limitations-and-roadmap).

---

## 2. System Overview

### 2.1 Processing Pipeline

```mermaid
flowchart LR
    subgraph Truth["Truth Model"]
        Att["True attitude A<br/>(RA, Dec, roll)"]
        Cat6["Image catalog<br/>V ≤ 6.0 (5,044 stars)"]
    end
    subgraph Sensor["Sensor Simulation"]
        Proj["Pinhole projection<br/>(cone search)"]
        PSF["Pixel-integrated<br/>Gaussian PSF"]
        Noise["Shot + read noise,<br/>background, saturation,<br/>hot pixels"]
    end
    subgraph Proc["Image Processing"]
        BG["Background & noise<br/>(median / MAD)"]
        Spike["Hot-pixel<br/>suppression"]
        Blob["5σ threshold,<br/>8-connected blobs"]
        Cen["Windowed centroid,<br/>edge exclusion"]
    end
    subgraph ID["Identification"]
        DB["Pair database<br/>(k-vector bins)"]
        Tri["Triangle hypotheses<br/>+ handedness"]
        Ver["Full-field verification<br/>(≥ 5 stars ≤ 1.5 px)"]
    end
    subgraph Est["Attitude"]
        Q["Weighted q-method<br/>(1/σᵢ²)"]
        Rej["Subset-consistency<br/>outlier rejection"]
        Chk["Residual check,<br/>covariance"]
    end
    subgraph Trk["Tracking Mode"]
        Pred["Prediction: previous Â<br/>propagated with gyro ω"]
        ROI["ROI windows on<br/>predicted streaks"]
    end
    Rate["Body rate ω<br/>(motion blur)"] --> PSF
    Att --> Proj
    Cat6 --> Proj --> PSF --> Noise --> BG --> Spike --> Blob --> Cen --> Tri
    DB --> Tri --> Ver --> Q --> Rej --> Chk --> Out["Estimated attitude Â,<br/>quaternion, covariance, matches"]
    Noise --> ROI
    Out -. next frame .-> Pred --> ROI --> Q
    Out -. compare with A .-> Err["Cross-boresight /<br/>roll / total error"]
```

### 2.2 Module Structure

| File | Role | Depends on |
| :--- | :--- | :--- |
| `js/startracker.js` | All algorithms as pure functions: frames, camera model, catalog handling, image synthesis, detection, pair database, identification, q-method, error metrics. UMD module (`window.StarTracker` in the browser, `require()` in Node). | nothing |
| `js/star_catalog.js` | Generated catalog data (`STAR_CATALOG`). | nothing |
| `js/mode_tracker.js` | Mode 3 UI: celestial sphere, spacecraft rig and FOV pyramid (Three.js), sensor-frame canvas, telemetry, controls, auto-track and Monte Carlo. Exposes `window.TrackerMode`. | `StarTracker`, `STAR_CATALOG`, globals from `index.html` (`THREE`, `scene`, `camera`, `controls`, `playHumSound`) |
| `tools/build_star_catalog.js` | Regenerates `js/star_catalog.js` from the source data. | Node |
| `tools/benchmark_star_tracker.js` | Seeded Monte Carlo benchmark; prints the tables of [§10](#10-measured-performance). | Node |
| `tests/startracker.test.js` | Automated verification ST-01 … ST-18. | `node:test` |

All modules are classic scripts with no build step, so the suite still runs when
`index.html` is opened directly from disk (`file://`). Browsers block ES modules and
Web Workers on `file://`.

### 2.3 Runtime Data Flow in the UI

1. A slider, target button or the auto-slew timer updates the **true attitude**
   `(ra, dec, roll)`, the body rate and the sensor parameters in `TrackerMode.state`.
   In auto-slew the true attitude is propagated physically with the body rate
   (`propagateAttitude`), and the simulation time advances.
2. `capture()` builds the camera (`makeCamera`). If the FOV or the ID-catalog limit
   changed, it rebuilds the identification catalog and pair database
   (`ensureDatabase`, typically 15–110 ms).
3. `renderImage` (with motion blur) and `detectStars` run.
4. **Tracking mode** (if enabled and a previous estimate exists): the last estimate
   is propagated with the gyro rate (the true rate plus a uniform ±0.01°/s error per
   axis) to the current time, and `track` measures the ROI windows. If tracking fails,
   or there is no estimate, `identify` (lost-in-space) is used. The "Solver" telemetry
   field shows `TRACKING (ROI)`, `LOST-IN-SPACE` or `REACQUIRE (track: reason)`.
5. Results update the sensor canvas (including ROI rectangles), the telemetry panel and
   the 3D markers. An accepted solution becomes the prior for the next capture.

Rendering, detection and identification together take about 50–100 ms per frame in the
browser, on the main thread.

---

## 3. Reference Frames and Conventions

### 3.1 Inertial Frame

ICRS (International Celestial Reference System), equatorial. A star at right ascension
$\alpha$ and declination $\delta$ has the unit vector

$$\mathbf{r} = \begin{bmatrix} \cos\delta\cos\alpha \\ \cos\delta\sin\alpha \\ \sin\delta \end{bmatrix}.$$

$+Z$ points to the north celestial pole, and $+X$ to the vernal equinox ($\alpha = 0$).

### 3.2 Camera Body Frame

The camera body frame is right-handed and follows the computer-vision convention:

| Axis | Direction |
| :--- | :--- |
| $+Z$ | Boresight (optical axis, pointing out at the sky) |
| $+X$ | Image right (increasing column $u$) |
| $+Y$ | Image **down** (increasing row $v$) |

A real camera looking out at the sky with north up sees **east on the left**: the sky
is viewed from inside the celestial sphere. This simulation reproduces that
orientation exactly (verified by ST-03). An earlier internal draft used $+Y$ = up,
which mirrored the sky, and was corrected.

### 3.3 Attitude Matrix and Quaternion

The attitude matrix $A$ (direction cosine matrix) maps inertial vectors into the body
frame:

$$\mathbf{b} = A\,\mathbf{r}, \qquad A = \begin{bmatrix} \hat{\mathbf{x}}_B^T \\ \hat{\mathbf{y}}_B^T \\ \hat{\mathbf{z}}_B^T \end{bmatrix}$$

The rows of $A$ are the body axes expressed in ICRS. The quaternion uses the
**scalar-last Shuster convention**, $\mathbf{q} = [q_1, q_2, q_3, q_4]^T = [\mathbf{q}_v^T, q_4]^T$:

$$A(\mathbf{q}) = (q_4^2 - \lVert\mathbf{q}_v\rVert^2)\,I_3 + 2\,\mathbf{q}_v\mathbf{q}_v^T - 2\,q_4\,[\mathbf{q}_v\times]$$

The sign is normalised to $q_4 \ge 0$.

### 3.4 Pointing Parameters (RA, Dec, Roll)

The UI describes attitude as a boresight direction $(\alpha_0, \delta_0)$ plus a roll
angle $\phi$. At the boresight, define the local tangent-plane basis that corresponds
to the image axes at $\phi = 0$:

$$\hat{\mathbf{w}} = \begin{bmatrix} \sin\alpha_0 \\ -\cos\alpha_0 \\ 0 \end{bmatrix} \ \text{(west → image right)}, \qquad
\hat{\mathbf{s}} = \begin{bmatrix} \sin\delta_0\cos\alpha_0 \\ \sin\delta_0\sin\alpha_0 \\ -\cos\delta_0 \end{bmatrix} \ \text{(south → image down)}$$

Then

$$\hat{\mathbf{z}}_B = \mathbf{r}(\alpha_0, \delta_0), \quad
\hat{\mathbf{x}}_B = \cos\phi\,\hat{\mathbf{w}} + \sin\phi\,\hat{\mathbf{s}}, \quad
\hat{\mathbf{y}}_B = -\sin\phi\,\hat{\mathbf{w}} + \cos\phi\,\hat{\mathbf{s}}$$

Positive roll rotates the camera about the boresight from $+X$ toward $+Y$. The
inverse (`pointingFromAttitude`) recovers
$\phi = \operatorname{atan2}(\hat{\mathbf{x}}_B\cdot\hat{\mathbf{s}},\ \hat{\mathbf{x}}_B\cdot\hat{\mathbf{w}})$.
Round-trip accuracy is better than $10^{-9}$° (ST-02).

> At the celestial poles ($\delta_0 = \pm 90°$) the west/south basis is undefined, so
> roll is not meaningful there. The UI therefore limits auto-track to $|\delta| \le 89°$.

### 3.5 Image Coordinates

Pixel coordinates are continuous: pixel $(i, j)$ covers $[i, i+1) \times [j, j+1)$,
so its centre is at $(i + 0.5, j + 0.5)$. The principal point (boresight) is at
$(c_x, c_y) = (W/2, H/2)$.

### 3.6 Scene Mapping (3D View Only)

Three.js uses a $y$-up world. The 3D view maps inertial vectors with
$(x, y, z)_{\text{scene}} = (x, z, -y)_{\text{ICRS}}$, a proper rotation, so celestial
north appears "up". This mapping affects visualisation only, never the algorithms.

---

## 4. Star Catalog

### 4.1 Source and Provenance

| Item | Value |
| :--- | :--- |
| Source | `stars.6.json` and `starnames.json` from the [`d3-celestial`](https://github.com/ofrohn/d3-celestial) npm package (v0.7.35) |
| Underlying data | ESA Hipparcos catalogue (HIP numbers, $V$ magnitudes, ICRS positions) |
| License | BSD 3-Clause, © 2015 Olaf Frohn. Full text in [`libs/LICENSE-d3-celestial.txt`](../libs/LICENSE-d3-celestial.txt) |
| Generator | `node tools/build_star_catalog.js <d3-celestial>/data 6.0` |
| Content | 5,044 stars with $V \le 6.0$, sorted by magnitude; 2,963 with a proper name or Bayer/Flamsteed designation |
| Size | 187 KiB |

The Yale Bright Star Catalogue was considered first. Its distribution servers are not
reachable from the development environment, and the Hipparcos-derived data offers
equivalent coverage with better astrometry.

To regenerate:

```bash
npm pack d3-celestial && tar xzf d3-celestial-*.tgz
node tools/build_star_catalog.js package/data 6.0
```

### 4.2 Data Format

```js
STAR_CATALOG = {
  count: 5044,
  stride: 4,
  STARS: [hip, raDeg, decDeg, vmag,  hip, raDeg, decDeg, vmag,  ...], // flat, sorted by vmag
  NAMES: { "32349": "Sirius", "88": "τ Phe", ... }                     // HIP -> label
};
```

The source longitude in $[-180°, 180°]$ is converted to right ascension in
$[0°, 360°)$. Positions are rounded to $10^{-4}$° (0.36″), magnitudes to 0.01.
Spot checks: Sirius (HIP 32349) α = 101.2872°, δ = −16.7161°; Polaris (HIP 11767)
δ = 89.2641° (ST-01).

### 4.3 Working Catalogs

`buildCatalog(data, maxMag)` creates the following arrays:

* `hip`, `ra`, `dec`, `mag` (per star) and `vec` (`Float64Array`, $3n$ unit vectors);
* `byDec` / `decSorted`: indices and values sorted by declination. These drive the
  **cone search** (`coneSearch`), which binary-searches the declination band
  $[\delta_c - \rho, \delta_c + \rho]$ and then tests $\mathbf{r}\cdot\mathbf{c} \ge \cos\rho$.
  This touches about $2\rho/180°$ of the catalog instead of all of it.

Two catalogs are used, as on real trackers:

| Catalog | Limit | Stars | Used for |
| :--- | :---: | ---: | :--- |
| Image catalog | $V \le 6.0$ | 5,044 | Rendering the "real sky" into the sensor frame |
| Identification (ID) catalog | $V \le 5.5$ (default, adjustable 4.0–6.0) | 2,851 | Pair database, verification, attitude solution |

Detected stars that are absent from the ID catalog are left unidentified. They act as
realistic "clutter" that the identification must tolerate.

### 4.4 Epoch

Positions are used as given (ICRS, Hipparcos epoch). Proper motion, parallax, and
annual and diurnal aberration are not applied. The same catalog renders the image and
identifies it, so this does not bias the simulated errors. It must be added before
comparing against a real sky image ([§15](#15-limitations-and-roadmap)).

---

## 5. Sensor Model and Image Synthesis

### 5.1 Geometry (Ideal Pinhole)

The focal length in pixels follows from the full field of view across the image width:

$$f = \frac{W/2}{\tan(\mathrm{FOV}/2)}$$

A body-frame vector $\mathbf{b}$ ($b_z > 0$) projects to

$$u = c_x + f\,\frac{b_x}{b_z}, \qquad v = c_y + f\,\frac{b_y}{b_z}$$

and the inverse (`unproject`) is $\mathbf{b} = \operatorname{normalize}\big((u - c_x)/f,\ (v - c_y)/f,\ 1\big)$.
Project and unproject agree to better than $10^{-9}$ px (ST-04).

| FOV | $f$ [px] (W = 1024) | Pixel scale at centre | FOV circumradius $\rho$ | Pair DB max angle $2\rho$ |
| :---: | ---: | ---: | ---: | ---: |
| 8° | 7,322 | 28.2″ | 5.65° | 11.3° |
| 10° | 5,852 | 35.2″ | 7.05° | 14.1° |
| **15°** (default) | **3,889** | **53.0″** | **10.55°** | **21.1°** |
| 20° | 2,904 | 71.0″ | 14.00° | 28.0° |
| 25° | 2,309 | 89.3″ | 17.41° | 34.8° |

Pixel scale $= \arctan(1/f)$; FOV circumradius $\rho = \arctan\!\big(\tfrac{\sqrt{(W/2)^2 + (H/2)^2}}{f}\big)$.

### 5.2 Photometry

A star of visual magnitude $V$ delivers

$$N_e = F_0 \cdot 10^{-0.4V} \cdot t_{\text{exp}}$$

photo-electrons in total, with $F_0 = 7.5 \times 10^6\ e^-/\text{s}$. This zero point
places a $V = 6$ star at 3,000 e⁻ in 100 ms, typical of small star trackers.

| Parameter | Symbol | Default | UI range |
| :--- | :---: | :---: | :---: |
| Detector size | $W \times H$ | 1024 × 1024 px | fixed |
| Field of view | FOV | 15° | 8–25° |
| PSF width | $\sigma_{\text{PSF}}$ | 1.0 px | fixed |
| Exposure | $t_{\text{exp}}$ | 100 ms | 10–400 ms |
| Zero-point flux | $F_0$ | $7.5\times10^6\ e^-/\text{s}$ | fixed |
| Background (sky + dark) | $B$ | 50 e⁻/px | fixed |
| Read noise | $\sigma_{\text{RN}}$ | 10 e⁻ rms | 0–80 e⁻ |
| Full well | $N_{\text{FW}}$ | 20,000 e⁻ | fixed |
| Hot pixels | $N_{\text{hot}}$ | 30 | 0–400 |

The resulting signal levels are listed in [§10.3](#103-centroid-accuracy-and-completeness-vs-magnitude).
Stars brighter than about $V \approx 2$ saturate their peak pixel at the default
exposure.

### 5.3 Point Spread Function (Exact Pixel Integration)

The optics are deliberately **defocused**, as on real star trackers, so that each star
covers several pixels. That makes sub-pixel centroiding possible. The PSF is a
circular Gaussian with width $\sigma = \sigma_{\text{PSF}}$, centred at $(u_0, v_0)$.

Sampling the Gaussian at pixel centres would introduce a position-dependent centroid
bias. Instead, the PSF is **integrated exactly over each pixel**, using the
separability of the Gaussian:

$$E_{ij} = \frac{N_e}{4}\left[\operatorname{erf}\!\Big(\tfrac{i+1-u_0}{\sqrt2\,\sigma}\Big) - \operatorname{erf}\!\Big(\tfrac{i-u_0}{\sqrt2\,\sigma}\Big)\right]\left[\operatorname{erf}\!\Big(\tfrac{j+1-v_0}{\sqrt2\,\sigma}\Big) - \operatorname{erf}\!\Big(\tfrac{j-v_0}{\sqrt2\,\sigma}\Big)\right]$$

$\operatorname{erf}$ uses Abramowitz & Stegun 7.1.26 ($|\varepsilon| < 1.5\times10^{-7}$).
Each star is rendered into a $(2\lceil 4\sigma\rceil + 1)^2 = 9 \times 9$ px window,
which contains about 99.99 % of the flux (99.987 % for ±4σ). Stars within 4σ outside the detector are
rendered too, so partial spots at the edge are physically correct.

### 5.4 Noise, Saturation and Hot Pixels

For every pixel, with signal $S = E_{ij} + B$:

$$\text{DN}_{ij} = \operatorname{clip}\!\Big(S + \sqrt{S + \sigma_{\text{RN}}^2}\;\mathcal{N}(0,1),\ 0,\ N_{\text{FW}}\Big)$$

* **Shot noise** uses the Gaussian approximation of Poisson statistics. It is
  accurate for $S \gtrsim 20\ e^-$, which always holds here because $B = 50$.
* **Read noise** is added in quadrature.
* **Saturation** clips at the full well. A saturated core becomes flat, which degrades
  the centroid of very bright stars ([§10.3](#103-centroid-accuracy-and-completeness-vs-magnitude)).
* **Hot pixels**: $N_{\text{hot}}$ random single pixels receive an extra
  $\mathcal{U}(2000, 10000)\ e^-$. They model radiation damage and cosmic rays.

### 5.5 Random Numbers

`makeRng(seed)` is the mulberry32 generator (32-bit state, period $2^{32}$) with a
Box–Muller Gaussian. Every test and benchmark is seeded and therefore exactly
reproducible. The UI seeds from the clock for interactive captures, and uses the
fixed seed 12345 for the Monte Carlo button.

### 5.6 Motion Blur

A spacecraft rotating at body rate $\boldsymbol\omega$ (rad/s, body frame) sees every
inertial direction move as $\dot{\mathbf b} = -\boldsymbol\omega \times \mathbf b$, so
the attitude evolves as

$$A(t) = R(-\boldsymbol\omega t)\,A(0)$$

where $R(\boldsymbol\theta)$ is the Rodrigues rotation matrix for the rotation vector
$\boldsymbol\theta$ (`rotationMatrix`, `propagateAttitude`; verified against the
kinematic equation by ST-13).

`renderImage(cat, cam, A, rng, { omega })` treats $A$ as the attitude at
**mid-exposure**, the time that the solution refers to. Each star is rendered as a
streak by summing the pixel-integrated PSF at $K$ sub-exposure positions:

$$t_q = T\Big(\frac{q + \tfrac12}{K} - \tfrac12\Big),\quad q = 0 \dots K-1, \qquad
K = \max\!\big(1, \lceil L / 0.25\,\text{px} \rceil\big)$$

each with flux $N_e/K$, where $L$ is the image-plane distance between the positions at
$t = \pm T/2$. With successive positions at most 0.25 px apart (a quarter of the PSF
σ), the sum cannot be distinguished from the continuous streak. Each star records its
`streakPx = L`.

| Rate (cross-boresight) | Streak length (15°, 100 ms) |
| :---: | :---: |
| 1°/s | 6.9 px |
| 2°/s | 13.8 px |
| 4°/s | 27.6 px |
| 6°/s | 41.5 px |
| 10°/s | 69 px |

The streak length is $\omega T f$: 1°/s moves a star by 360″ in 100 ms, or 6.8 px at
53″/px. A rotation **about the boresight** (roll) moves stars along arcs whose length
grows with the distance from the centre. 20°/s of roll gives a mean streak of 26 px.

The streak spreads the same flux over many more pixels, so the per-pixel signal-to-noise
ratio drops in proportion to the streak length. This sets the rate limit of
lost-in-space identification ([§10.5](#105-angular-rate-sweep-motion-blur-and-tracking)).

---

## 6. Image Processing: Detection and Centroiding

`detectStars(image, W, H, opts)` works on a copy of the frame, so the caller's frame
(used for display) stays untouched.

### 6.1 Background and Noise Estimation

The function subsamples about 20,000 pixels on a regular stride and computes

$$\hat{B} = \operatorname{median}(\text{DN}), \qquad \hat\sigma = 1.4826\cdot\operatorname{median}\big(|\text{DN} - \hat B|\big)$$

The median and MAD are robust: stars, hot pixels and saturated regions occupy far
less than 50 % of the pixels and do not bias them. With the default sensor,
$\hat B = 49.9$ and $\hat\sigma = 12.3\ e^-$, matching the expected
$\sqrt{50 + 10^2} = 12.2$.

### 6.2 Hot-Pixel and Cosmic-Ray Suppression

A pixel is a **spike** when its excess over the background exceeds $k\hat\sigma$
($k = 5$) and is more than 3× the largest neighbour's excess:

$$\text{DN}_p - \hat B > 3\cdot\max\!\Big(\max_{q \in \mathcal{N}_8(p)} \text{DN}_q - \hat B,\ k\hat\sigma\Big)$$

A spike is replaced by the median of its 8 neighbours.

**Rationale.** With $\sigma_{\text{PSF}} = 1$ px, a real star's peak pixel is only
about 1.6× brighter than its brightest neighbour, so real stars are never affected.
The suppression runs **before** labelling. Previously, a hot pixel 2 px from a star
merged into the star's blob and became its "peak", which pulled the centroid window
off the star (found during development and fixed; covered by ST-07).

### 6.3 Thresholding and Blob Labelling

* **Threshold:** $T = \hat B + 5\hat\sigma$ (about 112 e⁻ by default).
* **Labelling:** iterative flood fill with an explicit stack (`Int32Array`, no
  recursion), 8-connectivity.
* **Rejection:** blobs with fewer than 3 pixels (residual noise peaks, hot pixels).
* **Ranking:** blobs are sorted by integrated flux $\sum(\text{DN} - \hat B)$, and the
  brightest 30 usable blobs are kept.
* **Edge exclusion:** a blob is discarded when its centroid window (§6.4) reaches the
  detector edge (1 px margin). Its PSF is truncated, so its centroid is biased inward
  (by up to about 0.5 px). This bias caused a 71″ roll error in a sparse field before
  the rule was added (ST-11).

#### 6.3.1 Streak Length from Blob Moments

During labelling, the first and second moments of each blob's pixel coordinates are
accumulated. With the covariance eigenvalues $\lambda_1 \ge \lambda_2$, a line of
length $L$ blurred by the PSF has variance $L^2/12 + s^2$ along the line and $s^2$
across it, so

$$L \approx \sqrt{12\,(\lambda_1 - \lambda_2)}, \qquad \lambda_1 - \lambda_2 = \sqrt{(c_{xx} - c_{yy})^2 + 4c_{xy}^2}$$

A round spot gives $L \approx 0$ however bright (and therefore large) it is, and the
estimate does not depend on the streak direction, so diagonal streaks and roll arcs
are handled too. Measured: true mean streak 27.3 px, estimate 27.7 px at 4°/s;
2.0 px for static frames.

> **Design history.** A first version used the bounding-box diagonal. Saturated bright
> stars then looked "long" in static frames, and the fragment filter below wrongly
> removed faint stars (completeness for $V$ 5.5–6.0 fell from 99.7 % to 90.4 %). The
> moment-based length removed this side effect.

#### 6.3.2 Streak-Fragment Rejection

Under strong blur, a faint streak can drop below the threshold part-way and break into
short **fragments**, whose centroids sit several pixels from the star's mid-exposure
position. When the fragments of different stars are displaced the same way, they form
a *translated copy* of the true star pattern. That copy identifies the right stars but
yields an attitude off by the displacement. This happened in testing: at 6°/s, four
fragments displaced by 13.5 px produced a 0.2° error with a tiny fit residual, which
no internal consistency check can catch.

Bright stars always show the full streak. The frame's streak length is therefore
estimated as the median $L$ of the 5 brightest blobs. When it exceeds $2w = 6$ px,
blobs with $L < 0.6 \times$ that value are treated as fragments and not used.
`fragmentsRejected` and `streakPx` are reported. After this rule, no attitude error
above 0.1° occurred in 1,470 blurred lost-in-space trials (2–10°/s, three rotation
axes).

### 6.4 Centroiding

For each blob, an intensity-weighted centroid with the background subtracted is
computed in a window made of the union of the $(2w+1)^2 = 7 \times 7$ window around
the peak pixel and the blob's bounding box grown by 1 px. For compact spots this is
exactly the 7 × 7 window. For streaks it covers the whole streak. (A wider 3 px
margin around streaks was tested and was worse, because it added more background
noise than it recovered streak-end flux.) Only positive excesses are used:

$$\hat u = \frac{\sum_{p} \max(0, \text{DN}_p - \hat B)\,(i_p + 0.5)}{\sum_{p} \max(0, \text{DN}_p - \hat B)}, \qquad
\hat v = \frac{\sum_{p} \max(0, \text{DN}_p - \hat B)\,(j_p + 0.5)}{\sum_{p} \max(0, \text{DN}_p - \hat B)}$$

The 7 × 7 window spans ±3σ of the PSF, enough to capture the profile while limiting
the noise from background pixels. The measured accuracy is in
[§10.3](#103-centroid-accuracy-and-completeness-vs-magnitude): the median error
ranges from 0.005 px (bright, unsaturated) to 0.05 px ($V \approx 6$). Streak
centroids are unbiased with respect to the mid-exposure position (mean along-track
error $< 0.02$ px at 1°/s; ST-14).

#### 6.4.1 Per-Star Centroid Uncertainty

Each centroid carries an uncertainty, propagated from the pixel noise. Each pixel
contributes its variance (background and read noise $\hat\sigma^2$, plus its own shot
noise) times its squared lever arm:

$$\sigma_u^2 = \frac{\sum_p (\hat\sigma^2 + e_p)\,(x_p - \hat u)^2}{\big(\sum_p e_p\big)^2}, \quad
\sigma_v^2 \text{ likewise}, \qquad
\sigma_\star = \sqrt{\tfrac12(\sigma_u^2 + \sigma_v^2) + \sigma_{\text{sys}}^2}$$

with $e_p = \max(0, \text{DN}_p - \hat B)$.

* **Systematic floor** $\sigma_{\text{sys}} = 0.02$ px, added in quadrature. Without
  it, the brightest stars (photon σ ≈ 0.005 px) received about 40× the weight of faint
  ones, and their real 0.01–0.02 px errors (from faint neighbours and window
  truncation) dominated the roll tail. Over 80 frames per case:

  | Floor | Static roll p50 / p95 | 3°/s cross-boresight p50 | 3°/s roll p50 |
  | :---: | :---: | :---: | :---: |
  | none | 1.72″ / 10.01″ | 0.97″ | 6.20″ |
  | 0.01 px | 1.80″ / 8.77″ | 0.93″ | 6.24″ |
  | **0.02 px (chosen)** | **1.59″ / 6.69″** | **1.03″** | **6.48″** |
  | 0.05 px | 1.81″ / 7.12″ | 1.12″ | 6.61″ |
  | unweighted (equal σ) | 1.93″ / 7.74″ | 1.60″ | 9.70″ |

* **Saturation floor:** if the window contains a pixel at ≥ 98 % of the saturation
  level, $\sigma_\star \ge 0.15$ px, because a flat core biases the centroid beyond
  photon statistics. The saturation level is taken from `opts.saturationLevel`, or
  inferred from the frame: clipped pixels all hold exactly the full-well value, so a
  maximum shared by at least 2 pixels is the saturation level. Omitting the floor
  allowed a 61.6″ error in a sparse field (ST-12).

### 6.5 Output

`{ stars: [{u, v, flux, pixels, sigmaPx, saturated, lengthPx}], background, noise, threshold, hotPixelsRemoved, streakPx, fragmentsRejected }`.
The stars are sorted by decreasing flux.

---

## 7. Star Identification (Lost-in-Space and Tracking)

### 7.1 Problem Statement

Given $n$ measured directions $\mathbf{b}_1 \dots \mathbf{b}_n$ (body frame, from the
centroids) and the ID catalog $\{\mathbf{r}_c\}$, find the correspondence
$i \mapsto c(i)$ such that $\mathbf{b}_i \approx A\,\mathbf{r}_{c(i)}$ for one rotation
$A$. The key invariant is that **angular distances do not depend on attitude**:

$$\angle(\mathbf{b}_i, \mathbf{b}_j) = \angle(\mathbf{r}_{c(i)}, \mathbf{r}_{c(j)})$$

Angles are computed as $\operatorname{atan2}(\lVert\mathbf{a}\times\mathbf{b}\rVert,\ \mathbf{a}\cdot\mathbf{b})$,
which, unlike $\arccos$, is accurate at small angles.

### 7.2 Pair Database (k-vector Style)

`buildPairDatabase(cat, maxAngle, bins = 4096)` stores **every** ID-catalog pair closer
than $\theta_{\max} = 2\rho$ (the FOV diameter), bucketed by angle:

1. **Pass 1 (count):** for each star $i$, find its neighbours with `coneSearch` within
   $\theta_{\max}$. For each $j > i$, increment `start[bin(θ_ij) + 1]`, where
   $\text{bin}(\theta) = \lfloor \theta/\theta_{\max} \cdot 4096 \rfloor$.
2. **Prefix sum:** `start[k]` becomes the first slot of bin $k$.
3. **Pass 2 (fill):** recompute and write `angle`, `a`, `b` into their bin slots.

Storage is three typed arrays (`Float64Array angle`, `Int32Array a, b`): 16 bytes per
pair plus 16 KiB of bin offsets. A range query $[\theta - \tau, \theta + \tau]$
(`pairsInRange`) scans only the bins overlapping the interval. At the default
tolerance this is about 6 bins of 31″ each.

| Configuration | ID stars | Pairs | Memory | Build time (Node) |
| :--- | ---: | ---: | ---: | ---: |
| FOV 15°, $V \le 5.5$ (default) | 2,851 | 153,300 | 2.5 MB | 38 ms |
| FOV 8°, $V \le 5.5$ | 2,851 | 45,938 | 0.7 MB | 15 ms |
| FOV 25°, $V \le 5.5$ | 2,851 | 392,152 | 6.3 MB | 87 ms |
| FOV 15°, $V \le 6.0$ | 5,044 | 474,841 | 7.6 MB | 107 ms |

> **Design history.** A first version stored a `Map` of neighbours per star and sorted
> an array of `[angle, i, j]` tuples. In the worst UI configuration that took 2.4 s
> and 290 MB, so it was replaced by the two-pass binned layout above (0.46 s, about
> 20 MB at FOV 25°, $V \le 6.0$).

### 7.3 Triangle Hypotheses

1. **Candidate stars:** the $m = \min(8, n)$ brightest detections. Bright stars are
   most likely to be in the ID catalog and have the best centroids.
2. **Triangle order:** all $\binom{m}{3} = 56$ triples $(i, j, k)$, sorted by
   $i + j + k$ (brightest first), with ties broken by $k$.
3. **Geometric filters:** a triangle is skipped when its shortest side is
   $< 4\tau$ (ambiguous), or when its longest side exceeds $\theta_{\max}$.
4. **Side matching** with tolerance $\tau = 3 \times$ pixel scale (159″ by default):
   * the candidate pairs for side $ik$ are loaded into a `Map` (star → partners);
   * the candidate pairs for side $jk$ are loaded into a `Set` of unordered pair keys
     $\min(u,v)\cdot N + \max(u,v)$;
   * for each candidate pair of side $ij$, both orientations $(a, b)$ and $(b, a)$
     are tried, together with every partner $c$ of $a$ from side $ik$. The
     hypothesis is kept when $\{b, c\}$ is in the $jk$ set.
5. **Handedness check:** the hypothesis is kept only if the triple products agree:

$$\operatorname{sign}\big((\mathbf{b}_i\times\mathbf{b}_j)\cdot\mathbf{b}_k\big) = \operatorname{sign}\big((\mathbf{r}_a\times\mathbf{r}_b)\cdot\mathbf{r}_c\big)$$

Side lengths alone cannot distinguish a triangle from its mirror image; the
handedness check does. Without it, mirrored star fields produced false solutions
(ST-09).

### 7.4 Hypothesis Verification

For each surviving catalog triangle $(a, b, c)$:

1. Solve a provisional attitude from the three vector pairs (q-method, [§8.1](#81-wahbas-problem-and-the-davenport-q-method)).
2. Use `coneSearch` to find the ID-catalog stars within $\rho + 0.01$ rad of the
   provisional boresight, and project them onto the detector.
3. Match every detection to its nearest unused projected star within
   $\max(1.5\ \text{px},\ 4\sigma_\star)$, capped at 6 px (`matchToPrediction`). The
   per-star term widens the gate only for poorly measured detections (long, faint
   streaks). Compact stars keep the tight 1.5 px gate that makes chance coincidences
   negligible.
4. Accept the hypothesis at once when **5 stars** are verified (`acceptMatches`).
   Otherwise keep the best hypothesis so far, and stop after 4,000 hypotheses
   (`maxHypotheses`).
5. Pass the best hypothesis to `finalize` only if it verified at least
   `minMatches = 5` stars. Otherwise report "LOST".

**Why 5 stars and 1.5 px?** For a wrong hypothesis, the triangle itself supplies 3
"matches", so the hypothesis needs at least 2 more **chance coincidences**. With
$N_{\text{FOV}} \approx 15.5$ ID stars per 15° field
($2851 / 41{,}253\ \text{deg}^2 \times 225\ \text{deg}^2$), the probability that one
detection lands within $r = 1.5$ px of one of them is

$$p \approx \frac{N_{\text{FOV}}\,\pi r^2}{W H} = \frac{15.5 \cdot 7.07}{1{,}048{,}576} \approx 1.0\times10^{-4}$$

With about 20 detections, two coincidences occur with probability
$\binom{20}{2}p^2 \approx 2\times10^{-6}$ per hypothesis. That is $< 10^{-2}$ even
after the 4,000-hypothesis cap, and $\sim 4\times10^{-6}$ at the typical 1.7
hypotheses ([§10.4](#104-identification-search-effort)). An earlier version accepted
4 verified stars within 3 px ($p$ about 4× larger, one fewer coincidence needed).
It "solved" 8 of 20 mirrored fields.

### 7.5 Output

`identify(detections, cam, cat, db, opts)` returns
`{ ok, A, q, covariance, matches: [{det, cat, residualPx, residual, sigmaPx}], rejected, residualRms, hypothesesTested, trianglesTried, reason }`.
When `ok` is false, `reason` explains why: `too few stars`,
`no catalog triangle matched`, `only N stars verified`, or `fit residual … too large`.

| Option | Default | Meaning |
| :--- | :---: | :--- |
| `tolerance` | 3 × pixel scale | Side-length tolerance $\tau$ (rad) |
| `matchRadiusPx` | 1.5 | Verification radius |
| `maxTriangleStars` | 8 | Brightest detections used to form triangles |
| `minMatches` | 5 | Verified stars needed to declare an identification |
| `acceptMatches` | 5 | Verified stars that end the search early |
| `maxHypotheses` | 4,000 | Search cap |
| `maxResidualPx` | 0.6 | Maximum final fit rms (see §8.3) |

### 7.6 Tracking Mode: Region-of-Interest Centroiding

Once an attitude is known, re-running the combinatorial search on every frame is
unnecessary and, under motion blur, it fails. `track(image, cam, cat, Apred, { omega })`
implements the tracking mode of real star trackers.

**Prediction.** The caller propagates the last accepted estimate with the gyro rate:
$A_{\text{pred}} = R(-\tilde{\boldsymbol\omega}\,\Delta t)\,\hat A_{\text{prev}}$. The
UI, tests and benchmark use $\Delta t = 0.5$ s and a gyro error that is uniform in
±0.01°/s per axis, which gives a prediction error of about 18″ (0.3 px).

**Windows.** For each ID-catalog star in the predicted field, the streak end points
are projected at $t = \pm T/2$ using the gyro rate. The **acquisition window** is
their bounding box plus a 5 px margin, which covers the prediction error. Windows
that do not lie fully on the detector are skipped. The 25 brightest predicted stars
are measured.

**Two-stage centroiding.**

1. **Acquisition:** the background-subtracted centroid over the whole acquisition
   window, **without any threshold**. A faint streak that is broken into fragments,
   or never crosses the blob threshold at all, is still measured with its full flux.
   This is what lets tracking work where lost-in-space detection fails.
2. **Refinement:** a tight window (streak extent ± 3 px, i.e. 3σ of the PSF) is
   re-centred on the measured centroid and measured again, twice. This removes the
   background pixels that the prediction margin added, and makes the result
   independent of the prediction error. (Using only positive pixels in this stage was
   tested and was worse: combined with re-centring it biases the centroid.)

A window is used if its SNR $= F/\sqrt{N_{\text{pix}}\hat\sigma^2 + F} \ge 6$. Its
centroid σ is propagated from the pixel noise exactly as in §6.4.1, including the
systematic and saturation floors.

**Solution.** The identities are known from the prediction, so there is no
combinatorial search and nothing to mis-associate. The attitude is solved with the
same weighted q-method, outlier rejection and residual check (`finalize`, §8), and
needs only 4 stars.

**Failure behaviour.** If the prediction is wrong by more than the window margin, the
stars fall outside their windows. Too few windows then pass the SNR test, or the fit is
inconsistent, and tracking reports failure instead of a wrong attitude (ST-15: a 1°
prediction error never produced an accepted attitude worse than 60″). The caller then
falls back to lost-in-space identification ("REACQUIRE").

**Output.** The same structure as `identify` with `mode: 'track'`, plus `detections`
(per window: `u, v, flux, snr, sigmaPx, window, cat`) and `windows` (all measured
windows with their SNR, drawn as rectangles on the sensor frame).

| Option | Default | Meaning |
| :--- | :---: | :--- |
| `omega` | `[0, 0, 0]` | Gyro body rate (rad/s), used for the streak windows |
| `windowMarginPx` | 5 | Acquisition margin around the predicted streak |
| `refineMarginPx` | ⌈3σ_PSF⌉ = 3 | Refinement margin |
| `minSnr` | 6 | Minimum window SNR |
| `maxWindows` | 25 | Brightest predicted stars measured |
| `minMatches` | 4 | Stars needed for a tracking solution |
| `background`, `noise` | estimated | Reuse the frame statistics from `detectStars` |

Measured trade-off ([§10.5](#105-angular-rate-sweep-motion-blur-and-tracking)):
tracking keeps a 100 % solution rate up to 10°/s, where lost-in-space falls to about
10 %. When static, its accuracy is somewhat lower than lost-in-space, because the
unthresholded windows include more background noise and occasionally the light of a
neighbouring star. Real trackers show the same trade-off.

---

## 8. Attitude Determination

### 8.1 Wahba's Problem and the Davenport q-Method

The optimal attitude minimises Wahba's loss (Wahba 1965):

$$L(A) = \tfrac12\sum_i w_i\,\lVert\mathbf{b}_i - A\,\mathbf{r}_i\rVert^2, \qquad A \in SO(3)$$

This is equivalent to maximising $\operatorname{tr}(A B^T)$ with the
**attitude profile matrix**

$$B = \sum_i w_i\,\mathbf{b}_i\mathbf{r}_i^T, \qquad \sigma = \operatorname{tr}B, \qquad
\mathbf{z} = \begin{bmatrix} B_{23} - B_{32} \\ B_{31} - B_{13} \\ B_{12} - B_{21} \end{bmatrix}$$

Davenport showed that $\operatorname{tr}(A(\mathbf{q})B^T) = \mathbf{q}^T K \mathbf{q}$
with the symmetric $4\times4$ matrix

$$K = \begin{bmatrix} B + B^T - \sigma I_3 & \mathbf{z} \\ \mathbf{z}^T & \sigma \end{bmatrix}$$

so the optimal quaternion is the **eigenvector of $K$ with the largest eigenvalue**
$\lambda_{\max}$, and $L_{\min} = \sum w_i - \lambda_{\max}$. The implementation
(`solveWahba`) uses the weights $w_i = 1/\sigma_{\star,i}^2$ from the per-star centroid
uncertainty (§6.4.1). Faint or motion-blurred stars therefore cannot dominate the
solution. The eigenproblem is solved with the cyclic **Jacobi rotation** method. That method is unconditionally stable for symmetric matrices and
needs 4.2 sweeps on average (maximum 5, measured over 2,000 noisy 10-star problems)
to drive the off-diagonal norm below $10^{-30}$. The quaternion is normalised and its sign fixed to $q_4 \ge 0$.
ST-05 verifies exact recovery ($< 10^{-9}$ rad) from 2–7 noiseless vectors.

The q-method was preferred to QUEST: QUEST's Newton iteration on the characteristic
polynomial is faster on flight processors but can lose accuracy near 180° rotations.
At $4\times4$, the full eigen-solution costs microseconds here.

### 8.2 Refinement and Outlier Rejection (`finalize`)

After identification, the attitude is re-solved from **all** verified stars. The
main outlier is a **blended star**: a detection merged with a nearby star that is not
in the ID catalog, whose centroid is pulled by about 0.5–1.5 px. With only about 5
matched stars, classical tests fail to find it:

* **plain residuals** fail because the least-squares fit (3 degrees of freedom)
  partially absorbs the outlier;
* **leave-one-out residuals** fail because every other leave-one-out fit still
  contains the outlier, which inflates all the residuals;
* thresholds based on a robust σ estimated from those residuals are inflated too.

The implemented **subset-consistency** test avoids all three problems:

```
while |matches| > minInliers (4):
    for each match n:  fit A_n (weighted) to matches \ {n}
                       score_n = sqrt(mean((residual_i / σ_i)²)) over that subset
    n* = argmin score_n                     # removing n* leaves the most self-consistent set
    d  = angle(A_{n*} r_{n*}, b_{n*})       # how far the clean subset predicts star n*
    if d ≤ max(0.4 px, 4 σ_{n*}): break     # n* is consistent -> no outlier
    reject n*
```

Genuine centroid errors are about 0.02 px (median) and rarely exceed 0.2 px
([§10.3](#103-centroid-accuracy-and-completeness-vs-magnitude)), so a clean subset
stands out clearly. Rejection may go down to **4 inliers**: identity was already
established with 5 verified stars, and 4 stars over-determine the attitude. ST-10
checks that a 1 px blend among exactly 5 stars is always rejected, leaving the
attitude within 1″ of the truth.

### 8.3 Final Consistency Check

The solution is accepted only if the rms residual of the inliers is at most
$\max(0.6\ \text{px},\ 3\cdot\text{rms}(\sigma_{\star,i}))$. The second term admits
blurred frames whose stars are legitimately less precise. Otherwise `identify` reports
`fit residual … too large`. The output includes the quaternion, the covariance (§8.4),
the inlier list with per-star residuals and σ, the rejected stars with their predicted
offsets, and `residualRms`.

### 8.4 Attitude Covariance

Every solution reports its expected accuracy, as flight trackers do. For inlier body
vectors $\mathbf b_i$ with angular uncertainties $s_i = \sigma_{\star,i} \times$ pixel
scale, the QUEST covariance (Shuster & Oh 1981) is

$$P = \Big(\sum_i \frac{I_3 - \mathbf b_i\mathbf b_i^T}{s_i^2}\Big)^{-1}$$

It is expressed in the body frame as the small-angle error vector
$[\theta_x, \theta_y, \theta_z]$. The UI and the result report
`covariance.sigmaCrossBoresight` $= \sqrt{P_{xx} + P_{yy}}$ and
`covariance.sigmaRoll` $= \sqrt{P_{zz}}$ (`attitudeCovariance`).

**Calibration.** The photon-noise σ alone under-predicted the errors (about 2×). With
the 0.02 px systematic floor included in every $\sigma_\star$, the covariance is
consistent with the measured errors without any further inflation
(`SIGMA_INFLATION = 1.0`). For a calibrated Gaussian, |roll error|/σ is half-normal
(median 0.67, p95 1.96), and cross-boresight error/σ has median 0.83 and p95 1.73.
The measured values are in
[§10.6](#106-covariance-consistency).

---

## 9. Error Metrics and Accuracy Theory

### 9.1 Error Definitions

With the estimate $\hat A$ and the truth $A$, the error rotation is
$\delta A = \hat A A^T$:

| Metric | Definition |
| :--- | :--- |
| Total error | $\theta = \operatorname{atan2}\!\big(\tfrac12\lVert\text{vee}(\delta A - \delta A^T)\rVert,\ \tfrac12(\operatorname{tr}\delta A - 1)\big)$, which is accurate at small angles |
| Cross-boresight (pointing) error | $\angle(\hat{\mathbf{z}}_B, \mathbf{z}_B)$: how far the boresight is off |
| Roll error | $|\arcsin(\tfrac12(\delta A_{12} - \delta A_{21}))|$: rotation about the boresight |
| Fit residual | rms over the inliers of $\angle(\hat A\,\mathbf{r}_i, \mathbf{b}_i)$, a per-star noise indicator |

A solution with $\theta > 60''$ is counted as **degraded/false**. A wrong
identification gives errors of degrees, while honest solutions in this configuration
are below 10″. The UI shows such a solution as "DEGRADED / FALSE".

### 9.2 Why Roll Is Less Accurate Than Pointing

Let $\sigma_\star$ be the per-star angular measurement noise (2D rms) and $N$ the
number of stars.

* **Cross-boresight:** each star constrains both pointing axes directly. Averaging
  gives

$$\sigma_{\text{xb}} \approx \frac{\sigma_\star}{\sqrt N}$$

* **Roll:** only the tangential component of each star's error
  ($\sigma_\star/\sqrt2$) constrains rotation, and it acts through a lever arm equal
  to the star's distance $\rho_i$ from the boresight:

$$\sigma_{\text{roll}} \approx \frac{\sigma_\star/\sqrt2}{\rho_{\text{rms}}\sqrt N}$$

For stars spread uniformly over a square field of half-width $h = 7.5°$,
$\rho_{\text{rms}} = h\sqrt{2/3} = 6.1° = 0.107$ rad.

**Check against measurement (baseline, [§10.1](#101-accuracy-and-robustness)):**
$\sigma_\star \approx 1.76''$ (measured fit rms) and $N \approx 13.8$ give

| | Prediction | Measured |
| :--- | ---: | ---: |
| Cross-boresight | $1.76/\sqrt{13.8} = 0.47''$ | mean 0.44″ |
| Roll | $1.24/(0.107\cdot3.71) = 3.1''$ (rms) | mean 2.51″ (≈ 0.8 × rms for a half-normal) |

These closed-form estimates are the isotropic, equal-weight special case of the
covariance in [§8.4](#84-attitude-covariance), which the solver computes per frame
from the actual star positions and uncertainties.

**Under motion blur** the per-star error becomes strongly anisotropic: large along
the streak, small across it. A rotation about the image vertical axis makes the
along-track errors of stars at different heights act like a rotation about the
boresight. Roll accuracy therefore degrades fastest: at 4°/s the roll mean is 14″
against 2.5″ static ([§10.5](#105-angular-rate-sweep-motion-blur-and-tracking)).

The roll lever arm is only about 0.1 rad, which is why roll error is about 6× the
pointing error. This is the well-known behaviour of single-head star trackers, and
the reason spacecraft that need precise 3-axis attitude fly 2–3 heads that are
mutually inclined.

---

## 10. Measured Performance

All numbers come from `node tools/benchmark_star_tracker.js 100 12345`: 100 attitudes
per case, uniformly distributed on SO(3) (uniform boresight on the sphere, uniform
roll), with the same seed for every case. "Solved" excludes degraded/false solutions.
Sections 10.1–10.4 are static frames with lost-in-space identification. Section 10.5
adds motion blur and tracking, and 10.6 checks the reported covariance.

### 10.1 Accuracy and Robustness

| Case | Solved | Lost | False (>60″) | Cross-boresight mean / p95 [″] | Roll mean / p95 [″] | Detected / identified | Fit rms [″] |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Baseline** (15°, 100 ms, RN 10 e⁻, 30 hot px, V ≤ 5.5) | **100** | 0 | **0** | **0.44 / 1.12** | **2.51 / 6.69** | 22.8 / 13.8 | 1.76 |
| FOV 8° | 35 | 65 | 0 | 0.39 / 1.11 | 3.41 / 9.42 | 7.2 / 6.5 | 0.99 |
| FOV 10° | 63 | 37 | 0 | 0.36 / 0.73 | 3.93 / 8.89 | 11.1 / 7.8 | 1.04 |
| FOV 20° | 100 | 0 | 0 | 0.44 / 1.04 | 1.90 / 5.22 | 29.4 / 22.9 | 2.34 |
| FOV 25° | 100 | 0 | 0 | 0.39 / 1.11 | 1.56 / 4.01 | 29.5 / 28.2 | 2.64 |
| ID catalog V ≤ 4.5 | 42 | 58 | 0 | 0.53 / 1.08 | 3.49 / 14.08 | 22.8 / 6.9 | 1.09 |
| ID catalog V ≤ 5.0 | 86 | 14 | 0 | 0.48 / 1.13 | 3.15 / 9.32 | 22.8 / 8.7 | 1.23 |
| ID catalog V ≤ 6.0 | 100 | 0 | 0 | 0.42 / 1.04 | 2.30 / 5.20 | 22.8 / 22.8 | 2.44 |
| Exposure 20 ms | 100 | 0 | 0 | 1.11 / 2.25 | 7.74 / 22.93 | 22.0 / 13.8 | 6.43 |
| Exposure 50 ms | 100 | 0 | 0 | 0.63 / 1.39 | 4.25 / 11.39 | 22.8 / 13.8 | 2.98 |
| Exposure 400 ms | 100 | 0 | 0 | 0.20 / 0.51 | 1.17 / 2.89 | 22.8 / 13.8 | 0.87 |
| Read noise 30 e⁻ | 100 | 0 | 0 | 0.71 / 1.70 | 4.84 / 12.91 | 22.8 / 13.8 | 3.48 |
| Read noise 60 e⁻ | 100 | 0 | 0 | 1.08 / 2.36 | 7.77 / 20.85 | 22.1 / 13.8 | 6.20 |
| Hot pixels 0 | 100 | 0 | 0 | 0.42 / 0.91 | 2.44 / 8.01 | 23.1 / 14.9 | 1.68 |
| Hot pixels 300 | 100 | 0 | 0 | 0.42 / 0.91 | 2.74 / 7.57 | 22.3 / 13.5 | 1.75 |

**Interpretation:**

* **No false solutions in any of the 1,500 trials.** When the information is
  insufficient, the tracker reports "lost" instead of returning a wrong attitude.
  That is the safe failure mode for an attitude control system.
* **Sky coverage is limited by star count, not by noise.** Narrow fields (8–10°) and
  small ID catalogs ($V \le 4.5$–5.0) fail in sparse regions because fewer than 5
  identifiable stars are in view. Real trackers trade catalog size (memory, ID time)
  against coverage in the same way.
* **Accuracy is limited by noise.** Exposure and read noise change $\sigma_\star$ and
  scale the errors as predicted by [§9.2](#92-why-roll-is-less-accurate-than-pointing).
  For example, 20 ms against 100 ms gives about 2.5× the error, close to the
  shot-noise expectation $\sqrt5 \approx 2.2$ combined with the larger relative
  weight of the background.
* **A wider FOV improves roll** (longer lever arm) but not pointing: the larger pixel
  scale cancels the larger number of stars.
* **Hot pixels are harmless** up to at least 300 per frame.
* **Effect of weighting (v2.1):** compared with the unweighted v2.0 solver
  (cross-boresight 0.48″ / 0.92″, roll 2.86″ / 6.93″), the means improve (0.44″,
  2.51″) and the roll p95 is unchanged (6.69″).

### 10.2 Timing

Node.js, single thread (the browser is similar: render about 50–90 ms, detect about
20–45 ms, identify 1–4 ms, tracking 2–9 ms):

| Case | ID stars | Pairs | DB build [ms] | Render [ms] | Detect [ms] | Identify mean / max [ms] |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline | 2,851 | 153,300 | 39 | 38.3 | 18.4 | 0.70 / 3.1 |
| FOV 8° | 2,851 | 45,938 | 16 | 40.0 | 16.3 | 0.82 / 4.6 |
| FOV 25° | 2,851 | 392,152 | 82 | 38.1 | 16.1 | 1.52 / 6.0 |
| ID catalog V ≤ 4.5 | 921 | 16,417 | 6 | 39.0 | 16.2 | 0.81 / 5.2 |
| ID catalog V ≤ 6.0 | 5,044 | 474,841 | 111 | 41.5 | 17.4 | 1.31 / 9.4 |

Rendering is dominated by noise generation for $10^6$ pixels, and detection by the
full-frame spike filter and threshold pass. Identification is sub-millisecond on
average because the first triangle of the brightest stars is almost always correct.
Tracking (`track`) takes about 8 ms in Node, independent of the angular rate.

### 10.3 Centroid Accuracy and Completeness vs Magnitude

Baseline sensor, 200 random static frames; distances are to the true projected
position.

| V | Stars | Detected | Median error [px] | p95 error [px] | Signal [e⁻] | Peak pixel [e⁻] (approx.) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.0–0.5 | 8 | 100.0 % | 0.022 | 0.056 | 595,746 | 20,000 (sat.) |
| 0.5–1.0 | 3 | 100.0 % | 0.010 | 0.011 | 375,890 | 20,000 (sat.) |
| 1.0–1.5 | 15 | 100.0 % | 0.011 | 0.247 | 237,171 | 20,000 (sat.) |
| 1.5–2.0 | 22 | 100.0 % | 0.005 | 0.008 | 149,645 | 20,000 (sat.) |
| 2.0–2.5 | 39 | 100.0 % | 0.005 | 0.013 | 94,419 | 15,027 |
| 2.5–3.0 | 89 | 100.0 % | 0.007 | 0.031 | 59,575 | 9,482 |
| 3.0–3.5 | 99 | 100.0 % | 0.008 | 0.020 | 37,589 | 5,982 |
| 3.5–4.0 | 220 | 100.0 % | 0.014 | 0.030 | 23,717 | 3,775 |
| 4.0–4.5 | 425 | 99.8 % | 0.018 | 0.039 | 14,964 | 2,382 |
| 4.5–5.0 | 705 | 99.3 % | 0.024 | 0.054 | 9,442 | 1,503 |
| 5.0–5.5 | 1,187 | 99.1 % | 0.036 | 0.077 | 5,957 | 948 |
| 5.5–6.0 | 2,261 | 99.6 % | 0.052 | 0.115 | 3,759 | 598 |

* **Faint end:** the error grows roughly as $1/\text{SNR}$; at $V \approx 6$ the SNR is
  about 50. Completeness stays above 99 %, so the detection limit lies fainter than
  the catalog limit.
* **Bright end:** saturation flattens the core. The centroid window now grows with the
  blob (§6.4) and covers the whole saturated spot. Compared with v2.0 the bright-star
  errors fell (V 0–0.5 median 0.094 → 0.022 px, p95 0.41 → 0.06 px). The remaining
  tail (p95 0.25 px for V 1.0–1.5) comes from close bright pairs and blends, which the
  saturation σ floor and the outlier rejection of
  [§8.2](#82-refinement-and-outlier-rejection-finalize) handle.
* The residual misses (0.2–0.9 %) are mainly close pairs that merge into a single
  blob.

### 10.4 Identification Search Effort

Over 200 baseline frames: on average **1.7 hypotheses** (maximum 6) were verified and
**1.0 triangle** was examined. The very first triangle of the three brightest stars
was always used. Outlier rejection removed at least one star in 9 of 200 frames
(4.5 %).

### 10.5 Angular Rate Sweep (Motion Blur and Tracking)

Baseline sensor (15°, 100 ms exposure), 100 random attitudes per rate. The tracking
prediction is the attitude 0.5 s earlier, propagated with a gyro rate that has a
uniform ±0.01°/s error per axis. "Gross" counts solutions with an error above 0.1°.

| Rate | Mean streak [px] | LIS solved | LIS gross | LIS cross-bs / roll mean [″] | Track solved | Track gross | Track cross-bs / roll mean [″] | Roll err/σ median (LIS / track) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0°/s | 0.0 | 100 | 0 | 0.39 / 2.67 | 100 | 0 | 0.52 / 3.28 | 0.53 / 0.50 |
| 1°/s cross-boresight | 6.8 | 100 | 0 | 0.58 / 3.90 | 100 | 0 | 0.81 / 4.82 | 0.58 / 0.52 |
| 2°/s cross-boresight | 13.7 | 100 | 0 | 1.02 / 6.80 | 100 | 0 | 1.29 / 8.66 | 0.65 / 0.66 |
| 3°/s cross-boresight | 20.5 | 98 | 0 | 1.35 / 8.42 | 100 | 0 | 1.96 / 12.00 | 0.56 / 0.58 |
| 4°/s cross-boresight | 27.3 | 98 | 0 | 1.99 / 14.25 | 100 | 0 | 2.62 / 16.88 | 0.70 / 0.65 |
| 6°/s cross-boresight | 41.0 | **57** | 0 | 1.87 / 16.49 | **100** | 0 | 3.75 / 29.75 | 0.54 / 0.68 |
| 8°/s cross-boresight | 54.7 | **37** | 0 | 2.79 / 16.85 | **99** | 0 | 5.01 / 45.41 | 0.49 / 0.66 |
| 10°/s cross-boresight | 68.4 | **23** | 0 | 2.57 / 19.30 | **98** | 1* | 7.26 / 53.60 | 0.67 / 0.65 |
| 20°/s roll | 16.7 | 98 | 0 | 1.15 / 8.67 | 100 | 0 | 1.36 / 11.63 | 0.70 / 0.66 |

\* The single "gross" tracking solution at 10°/s is **not a misidentification**. All 5
inlier stars are the correct catalog stars. Their streak centroids were off by about
1 px along the 68 px streaks (σ★ 0.6–0.95 px), which produced a 396″ roll error.
The covariance reported σ_roll = 199″ for that frame, so the error was 2σ and the
solution correctly declared itself imprecise.

**Interpretation:**

* **Lost-in-space limit about 4°/s** with this sensor. Beyond that, the faint streaks
  break up (fragment rejection, §6.3.2) or fall below the threshold, and fewer than
  5 identifiable stars remain. At 4°/s the "lost" rate is about 3 % (2.3–3.7 % over
  5 seeds × 300 attitudes). A single 100-attitude run, such as the UI's Monte Carlo
  button, can show anywhere from about 2 % to 10 % because of sampling.
* **Tracking extends the usable rate to at least 10°/s**, with ≥ 98 % solutions and no
  misidentification. The ROI windows integrate the whole predicted streak without a
  threshold.
* **Accuracy degrades roughly linearly with rate** in both modes, mainly in roll, as
  the along-track centroid noise grows with the streak length (§9.2). Tracking is
  slightly less precise than lost-in-space at the same rate: it uses fainter stars
  that lost-in-space cannot detect, and its unthresholded windows include more
  background. In exchange it has a far higher availability.
* **The covariance stays calibrated at every rate** (the roll err/σ median is
  0.49–0.70; the ideal is 0.67), so a downstream filter can weight each solution
  correctly.

### 10.6 Covariance Consistency

`node tools/benchmark_star_tracker.js 100 12345 cov`: error divided by the reported
1σ (§8.4).

| Solver | Rate | Solved | Cross-bs/σ median / p95 / >3σ | Roll/σ median / p95 / >3σ |
| :--- | :--- | ---: | ---: | ---: |
| Lost-in-space | 0°/s | 100 | 0.53 / 1.33 / 0 % | 0.40 / 1.49 / 0 % |
| Lost-in-space | 3°/s | 99 | 0.74 / 1.85 / 0 % | 0.73 / 2.15 / 0 % |
| Tracking | 0°/s | 100 | 0.62 / 1.74 / 0 % | 0.55 / 1.61 / 0 % |
| Tracking | 3°/s | 100 | 0.65 / 1.73 / 0 % | 0.61 / 1.79 / 0 % |
| Tracking | 8°/s | 100 | 0.71 / 2.17 / 0 % | 0.59 / 2.28 / 2 % |
| *Ideal Gaussian* | | | *0.83 / 1.73 / 0.01 %* | *0.67 / 1.96 / 0.3 %* |

The reported σ is slightly conservative for static frames (medians 0.40–0.62) and
very close to ideal under blur. Errors beyond 3σ are rare (at most 2 %), so the
covariance can safely gate solutions or weight them in a Kalman filter.

---

## 11. Failure Modes and Safeguards

| Failure mode | Effect without safeguard | Safeguard | Evidence |
| :--- | :--- | :--- | :--- |
| Mirror-image pattern | Triangle sides match the mirrored sky; 8/20 mirrored fields were "solved" | Handedness check; 5 verified stars within 1.5 px | ST-09: 0/20 |
| Chance coincidences | Wrong attitude accepted after many hypotheses | 5-star acceptance, 1.5 px radius, residual check | §7.4 probability estimate; 0 false in 1,500 trials |
| Hot pixel / cosmic ray | Spurious "star"; worse, a spike near a star captures that star's centroid window | Spike suppression before labelling; 3-pixel minimum blob size | ST-07 (200 hot px) |
| Blended star | Centroid pulled 0.5–1.5 px, giving up to about 100″ attitude error with 5 stars | Subset-consistency outlier rejection (down to 4 inliers) | ST-10; ST-12 |
| Star on the detector edge | Truncated PSF biases the centroid inward; 71″ roll error observed | Edge exclusion (4 px margin) | ST-11 |
| Saturated bright star | Flat core, larger centroid scatter | Robust background; outlier rejection; brightest stars are a minority of inliers | §10.3 |
| Sparse sky region | Fewer than 5 identifiable stars | Report LOST with a reason, never guess | §10.1 (FOV 8°, V ≤ 4.5) |
| Very short exposure / high read noise | Larger centroid noise | Accuracy degrades gracefully; identification unaffected down to 20 ms or 60 e⁻ | §10.1 |
| Coherently displaced streak fragments | A translated copy of the star pattern identifies the right stars at the wrong position; 0.2° error at 6°/s with a tiny residual | Moment-based streak length; fragments < 60 % of the frame's streak are not used | §6.3.2; 0 errors > 0.1° in 1,470 blurred LIS trials |
| Long faint streaks | Along-track centroid noise of 0.3–1.5 px | Per-star σ, weighted q-method, σ-aware gates and outlier test; covariance reports the degradation | §10.5–10.6 |
| Bright stars over-weighted | Photon σ ≈ 0.005 px makes the real 0.01–0.02 px systematic errors dominate (static roll p95 10″) | 0.02 px systematic σ floor | §6.4.1 table |
| Blur beyond the LIS limit | Too few detectable stars, so lost-in-space fails (23 % at 10°/s) | Tracking mode with ROI windows (≥ 98 % at 10°/s) | §10.5; ST-16 |
| Wrong tracking prior | ROI windows miss the stars | SNR test and residual check make tracking fail instead of being wrong; fall back to LIS | ST-15 (1° prior error) |
| Prior drift in closed loop | Errors could accumulate frame to frame | Each frame is re-solved absolutely from the stars; the prior only places the windows | ST-17 (20 frames, < 30″) |

---

## 12. User Guide (Mode 3 UI)

### 12.1 Controls (Left Panel)

| Control | Range / default | Effect |
| :--- | :--- | :--- |
| Target buttons | Orion (83.8°, −1.0°), Big Dipper (178°, +55°), Crux (187°, −60°), Random | Set the true attitude (roll 0, or random for Random), capture and re-frame the 3D view |
| Right Ascension α | 0–360°, step 0.1, default 83.8° | True boresight RA |
| Declination δ | −90…+90°, step 0.1, default −1.0° | True boresight Dec |
| Roll | 0–360°, step 0.5, default 0° | Rotation about the boresight (0 = north up, east left) |
| Field of View | 8–25°, default 15° | Rebuilds the FOV pyramid and the pair database |
| Exposure | 10–400 ms, default 100 ms | Signal level |
| Read Noise | 0–80 e⁻, default 10 e⁻ | Detector noise |
| Hot Pixels | 0–400, default 30 | Injected spikes per frame |
| ID Catalog Limit | V ≤ 4.0–6.0, default 5.5 | Identification catalog size (rebuilds the database) |
| Angular Rate | 0–10°/s, step 0.1, default 0 | Body rate during the exposure (motion blur) and for auto-slew |
| Rate axis | Cross-boresight (default) / Roll | Rotation about the image vertical axis (horizontal streaks) or about the boresight (arcs) |
| 🎯 Tracking Mode (ROI) | toggle, default ON | Use tracking (§7.6) when a previous solution exists; otherwise, or on failure, lost-in-space |
| 📸 Capture & Solve | — | Renders a new frame (new noise realisation) and solves it |
| 🛰️ Auto Slew & Track | toggle | Propagates the true attitude with the body rate (set to 2°/s if it was 0), advancing simulation time; capture and solve every 0.5 s. With tracking on, this is a closed acquisition → tracking loop |
| 📊 Monte Carlo | — | 100 random attitudes (seed 12345) with the current sensor and rate settings. Reports lost-in-space **and** tracking (gyro-propagated 0.5 s prior) success and accuracy. Runs in chunks of 4 per tick so the UI stays responsive |

Sliders update the 3D view continuously **while dragging**; the capture runs when the
slider is **released**.

### 12.2 3D View

* **Celestial sphere:** all 5,044 catalog stars in three size classes
  ($V \le 2$, $\le 3.5$, $\le 6$), plus the celestial equator. Celestial north is up.
* **Spacecraft rig:** bus, solar panels and the tracker baffle, oriented by the true
  attitude.
* **FOV pyramid:** shows the exact detector footprint. The small chevron on the far
  rectangle marks image "up" (north at roll 0).
* **Green rings:** the catalog stars identified in the last frame.

### 12.3 Sensor Frame (Right Panel)

* The 1024 × 1024 frame is displayed at 512 × 512 with **2 × 2 max-pooling**, so
  single-pixel star cores survive downsampling. The stretch is
  $\operatorname{asinh}\big((\text{DN} - \hat B)/3\hat\sigma\big)$, normalised to the
  full well, with gamma 0.8, so both the noise floor and bright stars are visible.
* **Green circle + label:** identified star (proper name, Bayer designation, or HIP
  number; labels on the 10 brightest).
* **Amber circle:** detected but not identified (fainter than the ID catalog, a
  rejected outlier, or the solve failed).
* **Cyan rectangles (tracking only):** the ROI windows that were measured; the circles
  are then the window centroids.
* Motion blur is visible as streaks. At high rates, faint streaks are near the noise
  floor of the display stretch.
* **Cross:** boresight. **N / E arrows:** north and east directions from the true
  attitude.

### 12.4 Telemetry

| Field | Meaning |
| :--- | :--- |
| Status | `ATTITUDE SOLVED · N STARS`, `DEGRADED / FALSE (x″ off)` (error > 60″ against the truth), or `LOST · reason` |
| Solver | `LOST-IN-SPACE`, `TRACKING (ROI)` or `REACQUIRE (track: reason)` |
| True α / δ / roll | Attitude used to render the frame |
| Est. α / δ / roll | Solved attitude |
| Cross-boresight err / Roll err | Actual errors against the truth (§9.1) |
| Predicted 1σ (xb / roll) | Covariance from the solution itself (§8.4), with no knowledge of the truth |
| Streak length | Mean true streak length of the stars in view |
| Stars detected / ID'd | Detections kept (≤ 30) / inliers used in the solution |
| Fit residual (rms) | In arcsec and pixels; about 0.03–0.1 px is nominal |
| Pixel scale | Arcsec per pixel at the centre |
| Render / detect / ID | Stage timings in ms; `+db` appears when the database was rebuilt |
| Monte Carlo | Lost-in-space: solved / lost / > 60″ counts, mean and p95 errors. Tracking: solved and mean errors. ID time, and the settings used |

---

## 13. API Reference

All functions are exported by `js/startracker.js` (`StarTracker.*` in the browser,
`require('./js/startracker.js')` in Node). Vectors are `[x, y, z]` arrays, matrices are
arrays of three row arrays, and angles are in radians unless named `…Deg`.

| Function | Signature → result | Notes |
| :--- | :--- | :--- |
| `radecToVec` | `(raDeg, decDeg) → r` | §3.1 |
| `vecToRadec` | `(v) → {ra, dec}` (deg) | RA in $[0, 360)$ |
| `attitudeFromPointing` | `(raDeg, decDeg, rollDeg) → A` | §3.4 |
| `pointingFromAttitude` | `(A) → {ra, dec, roll}` (deg) | Inverse of the above |
| `quatToMatrix` | `(q) → A` | Scalar-last Shuster convention |
| `rotationMatrix` | `(theta) → R` | Rodrigues; `theta` = axis × angle (rad) |
| `propagateAttitude` | `(A, omega, dt) → A(t)` | $R(-\boldsymbol\omega\,dt)\,A$ (§5.6) |
| `attitudeErrorAngle` | `(Aest, Atrue) → θ` | Total error |
| `attitudeErrorComponents` | `(Aest, Atrue) → {total, crossBoresight, roll, vector}` | §9.1 |
| `buildCatalog` | `(STAR_CATALOG, maxMag) → cat` | §4.3 |
| `coneSearch` | `(cat, center, radius) → index[]` | Declination-band search |
| `makeCamera` | `(opts) → cam` | Options as in the §5.2 table: `width, height, fovDeg, psfSigma, exposure, zeroPointFlux, background, readNoise, fullWell, hotPixels` |
| `pixelScaleArcsec` / `fovRadius` | `(cam) → number` | §5.1 |
| `project` / `unproject` | `(cam, b) → {u, v} \| null` / `(cam, u, v) → b` | §5.1 |
| `starsInView` | `(cat, cam, A, margin=0) → [{index, u, v, mag}]` | Truth positions |
| `makeRng` | `(seed) → rng()`, plus `rng.gauss()` | mulberry32 + Box–Muller |
| `renderImage` | `(cat, cam, A, rng, {omega}?) → {image: Float32Array, truthStars}` | §5.3–5.6; `A` is the mid-exposure attitude; `truthStars[i].streakPx` |
| `estimateBackground` | `(image) → {background, noise}` | Median / MAD (§6.1) |
| `detectStars` | `(image, W, H, opts) → {stars, background, noise, threshold, hotPixelsRemoved, streakPx, fragmentsRejected}` | Options: `kSigma=5, minPixels=3, maxStars=30, window=3, edgeMargin=4, spikeRatio=3, saturationLevel (inferred), saturatedSigmaPx=0.15, systematicSigmaPx=0.02, fragmentRatio=0.6, inPlace=false` |
| `buildPairDatabase` | `(cat, maxAngle, bins=4096) → db` | §7.2 |
| `pairsInRange` | `(db, angle, tol) → pairIndex[]` | |
| `solveWahba` | `(bodyVecs, refVecs, weights?) → {A, q, loss}` | §8.1 |
| `attitudeCovariance` | `(bodyVecs, sigmasRad) → {P, sigmaCrossBoresight, sigmaRoll}` | §8.4 |
| `matchToPrediction` | `(detections, cam, cat, A, radiusPx, sigmaScale=4, maxRadiusPx=6) → matches` | Gated nearest-neighbour association (§7.4) |
| `identify` | `(detections, cam, cat, db, opts) → result` | Lost-in-space, §7.4–7.5, §8 |
| `track` | `(image, cam, cat, Apred, opts) → result` | Tracking mode, §7.6 |

Minimal end-to-end example (Node):

```js
const T = require('./js/startracker.js');
const DATA = require('./js/star_catalog.js');

const sky = T.buildCatalog(DATA, 6.0);           // render catalog
const idCat = T.buildCatalog(DATA, 5.5);         // identification catalog
const cam = T.makeCamera({ fovDeg: 15, hotPixels: 30 });
const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(cam));

const A = T.attitudeFromPointing(83.8, -1.0, 0); // Orion
const { image } = T.renderImage(sky, cam, A, T.makeRng(1));
const det = T.detectStars(image, cam.width, cam.height);
const sol = T.identify(det.stars, cam, idCat, db);

if (sol.ok) {
  const e = T.attitudeErrorComponents(sol.A, A);
  console.log(T.pointingFromAttitude(sol.A), e.crossBoresight / T.ARCSEC, e.roll / T.ARCSEC);
  console.log('predicted 1-sigma roll [arcsec]:', sol.covariance.sigmaRoll / T.ARCSEC);
}
```

Tracking a slewing spacecraft (closed loop, as in ST-17):

```js
const omega = [0, 4 * T.DEG, 0];                  // 4 deg/s cross-boresight
let truth = A, est = sol.A;                        // acquired by lost-in-space
for (let k = 0; k < 10; k++) {
  truth = T.propagateAttitude(truth, omega, 0.5);  // spacecraft moves for 0.5 s
  const gyro = omega;                              // (add gyro noise/bias here)
  const pred = T.propagateAttitude(est, gyro, 0.5);
  const frame = T.renderImage(sky, cam, truth, T.makeRng(k), { omega });
  const t = T.track(frame.image, cam, idCat, pred, { omega: gyro });
  if (!t.ok) break;                                // -> fall back to identify()
  est = t.A;
}
```

---

## 14. Verification

Run with `npm test` (Node 18+, no dependencies; also run by GitHub Actions on Node 18
and 22 for every push and pull request). The whole suite, including the CRTBP tests,
takes about 30 s.

| ID | Test | Acceptance criterion |
| :---: | :--- | :--- |
| ST-01 | Catalog positions | Sirius and Polaris at their ICRS coordinates (±0.001°); more than 5,000 stars; names present |
| ST-02 | Attitude round trip | 200 random attitudes: orthonormal ($10^{-12}$), right-handed, RA/Dec/roll recovered ($10^{-9}$°) |
| ST-03 | Sky orientation | Roll 0: a star 2° north appears straight up; a star east of the boresight appears **left** |
| ST-04 | Camera model | project ∘ unproject is the identity within $10^{-9}$ px (100 random pixels) |
| ST-05 | q-method | Exact recovery ($< 10^{-9}$ rad) from 2–7 noiseless vectors, 50 attitudes; unit quaternion |
| ST-06 | Centroiding | Median error < 0.1 px over 10 frames (5 brightest stars each) |
| ST-07 | Hot pixels | With 200 hot pixels, every detection lies within 2 px of a real star |
| ST-08 | Lost-in-space | 40 random attitudes: ≥ 95 % solved, no error > 60″, worst cross-boresight < 10″, every match is the imaged star (< 1 px) |
| ST-09 | Mirror rejection | 20 left-right mirrored fields: 0 solutions |
| ST-10 | Blend rejection | 10 fields with exactly 5 stars, one displaced 1 px: the displaced star is rejected; error < 1″ |
| ST-11 | Edge exclusion | A spot 1.2 px from the edge is discarded; an interior spot is centroided within 0.05 px |
| ST-12 | Sparse configurations | FOV 8° / V ≤ 5.5, FOV 15° / V ≤ 4.5, FOV 15° / V ≤ 5.0 (100 attitudes each): no solution with error > 60″ |
| ST-13 | Attitude kinematics | `propagateAttitude` matches $\dot{\mathbf b} = -\boldsymbol\omega\times\mathbf b$ (finite difference, 1e-5); forward/back returns within $10^{-12}$; stays orthonormal |
| ST-14 | Streak centroids | At 1°/s the streak is 6–8 px; the mean along-track error is < 0.02 px (no bias toward either end); the median \|error\| is < 0.1 px |
| ST-15 | Tracking prior handling | A 0.05° prior error converges to < 20″ (20 attitudes); a 1° prior error never yields an accepted attitude worse than 60″ |
| ST-16 | Tracking vs LIS at 6°/s | Tracking ≥ 95 % solved and more than LIS; no misidentification in either mode (every window measures its predicted star within 5 px) |
| ST-17 | Closed-loop tracking | 20 frames at (0.5, 2, 1)°/s with a gyro error of ±0.01°/s, each prior taken from the previous estimate: all tracked, error < 30″, no drift |
| ST-18 | Covariance consistency | 60 frames at 0–2°/s: the roll err/σ median is in (0.35, 1.0); the cross-boresight err/σ median is in (0.4, 1.2); ≤ 5 % beyond 3σ; roll is the weak axis |

ST-10 to ST-12 are regression tests for defects found while writing version 2.0 of this
document (§6.3, §8.2). Before those fixes, the benchmark showed 1 degraded solution in
each of three sparse configurations (errors of 72–104″, caused by a blended star and an
edge star). ST-12 also caught the missing saturation floor during version 2.1 work
(61.6″).

---

## 15. Limitations and Roadmap

| Area | Current state | Planned (phase 2) |
| :--- | :--- | :--- |
| Dynamics | ✅ Constant-rate motion blur (v2.1). Rate limits measured: LIS about 4°/s, tracking ≥ 10°/s (§10.5) | Rate changes within an exposure (jitter); rolling-shutter readout |
| Operating modes | ✅ Lost-in-space + ROI tracking with reacquisition (v2.1) | Gyro **bias** estimation; tracking-loss statistics over long slews; ID from a partial prior ("attitude-aided" mode) |
| Optics | Ideal pinhole, constant Gaussian PSF | Radial distortion and its calibration; field-dependent PSF; colour (B−V) effects |
| Stray light | None | Sun, Earth and Moon exclusion angles; background gradients; planets as false stars |
| Astrometry | Catalog positions as-is | Proper motion to the observation epoch, annual aberration (up to 20.5″), parallax |
| Estimation | ✅ Weighted single-frame q-method with calibrated covariance (v2.1) | Time series with a gyro-aided multiplicative extended Kalman filter (MEKF), using the per-frame covariance |
| Multi-head | One camera | Two or three heads for uniform 3-axis accuracy (§9.2) |
| Performance | Main thread, about 50–100 ms per frame in the browser; tracking measures only ROI windows, but the full frame is still rendered for display | Web Worker when served over HTTP; render only the ROI windows in tracking mode |

---

## 16. References

1. G. Wahba, "A Least Squares Estimate of Satellite Attitude," *SIAM Review* 7(3), 409, 1965.
2. P. B. Davenport, "A Vector Approach to the Algebra of Rotations with Applications," NASA TN D-4696, 1968.
3. M. D. Shuster and S. D. Oh, "Three-Axis Attitude Determination from Vector Observations," *J. Guidance and Control* 4(1), 70–77, 1981 (QUEST).
4. F. L. Markley and J. L. Crassidis, *Fundamentals of Spacecraft Attitude Determination and Control*, Springer, 2014.
5. C. C. Liebe, "Accuracy Performance of Star Trackers — A Tutorial," *IEEE Trans. Aerospace and Electronic Systems* 38(2), 587–599, 2002.
6. D. Mortari, "Search-Less Algorithm for Star Pattern Recognition," *J. Astronautical Sciences* 45(2), 179–194, 1997 (k-vector).
7. D. Mortari, M. A. Samaan, C. Bruccoleri and J. L. Junkins, "The Pyramid Star Identification Technique," *Navigation* 51(3), 171–183, 2004.
8. M. Abramowitz and I. A. Stegun, *Handbook of Mathematical Functions*, §7.1.26, 1964.
9. ESA, *The Hipparcos and Tycho Catalogues*, ESA SP-1200, 1997.
