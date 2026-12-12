/* =========================================================================
   STAR TRACKER CORE (pure functions, no DOM / Three.js dependency)

   Pipeline:  attitude -> synthetic sensor image -> centroid detection
              -> lost-in-space star identification -> attitude estimation

   Conventions
   - Inertial frame: ICRS unit vectors r = (cos d cos a, cos d sin a, sin d).
   - Attitude matrix A maps inertial -> camera body frame: b = A r.
     Camera body frame (computer-vision convention, right-handed):
     +Z boresight, +X image right, +Y image down. As with a real camera
     looking out at the sky, north-up puts east on the LEFT of the image.
   - Quaternion q = [q1, q2, q3, q4] (vector part first, q4 scalar) with
     A(q) = (q4^2 - |qv|^2) I + 2 qv qv^T - 2 q4 [qv x]   (Shuster convention).
   - Image coordinates are continuous pixels: column u in [0, W), row v in
     [0, H) growing downward; pixel (i, j) covers [i, i+1) x [j, j+1).

   Loaded as a classic <script> in the browser (window.StarTracker) and via
   require() in Node for tests.
   ========================================================================= */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.StarTracker = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const DEG = Math.PI / 180;
  const ARCSEC = DEG / 3600;

  /* ---------------------------------------------------------------------
     Small vector / matrix helpers (3-vectors as arrays, 3x3 as row arrays)
     --------------------------------------------------------------------- */
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
  const norm = (a) => Math.hypot(a[0], a[1], a[2]);
  const normalize = (a) => { const n = norm(a); return [a[0] / n, a[1] / n, a[2] / n]; };
  const matVec = (M, v) => [dot(M[0], v), dot(M[1], v), dot(M[2], v)];
  const transpose = (M) => [
    [M[0][0], M[1][0], M[2][0]],
    [M[0][1], M[1][1], M[2][1]],
    [M[0][2], M[1][2], M[2][2]]
  ];
  const matMul = (A, B) => {
    const Bt = transpose(B);
    return A.map((row) => Bt.map((col) => dot(row, col)));
  };

  /** Angle between two unit vectors, numerically stable for small angles. */
  function angleBetween(a, b) {
    return Math.atan2(norm(cross(a, b)), dot(a, b));
  }

  function radecToVec(raDeg, decDeg) {
    const a = raDeg * DEG;
    const d = decDeg * DEG;
    const cd = Math.cos(d);
    return [cd * Math.cos(a), cd * Math.sin(a), Math.sin(d)];
  }

  function vecToRadec(v) {
    let ra = Math.atan2(v[1], v[0]) / DEG;
    if (ra < 0) ra += 360;
    const dec = Math.asin(Math.max(-1, Math.min(1, v[2]))) / DEG;
    return { ra, dec };
  }

  /* ---------------------------------------------------------------------
     Attitude representations
     --------------------------------------------------------------------- */

  /** Local tangent-plane basis at (RA, Dec): image-right (west) and image-down (south). */
  function skyBasis(raDeg, decDeg) {
    const a = raDeg * DEG;
    const d = decDeg * DEG;
    const west = [Math.sin(a), -Math.cos(a), 0];
    const south = [Math.sin(d) * Math.cos(a), Math.sin(d) * Math.sin(a), -Math.cos(d)];
    return { west, south };
  }

  /**
   * Attitude matrix from boresight (RA, Dec) and roll (deg). Roll = 0 puts
   * celestial north up (-Y) and east to the left (-X), as in a real sky
   * image; positive roll rotates the camera about the boresight from +X
   * toward +Y. Rows are the body axes expressed in the inertial frame.
   */
  function attitudeFromPointing(raDeg, decDeg, rollDeg) {
    const z = radecToVec(raDeg, decDeg);
    const { west, south } = skyBasis(raDeg, decDeg);
    const c = Math.cos(rollDeg * DEG);
    const s = Math.sin(rollDeg * DEG);
    const x = [0, 1, 2].map((i) => c * west[i] + s * south[i]);
    const y = [0, 1, 2].map((i) => -s * west[i] + c * south[i]);
    return [x, y, z];
  }

  /** Inverse of attitudeFromPointing. */
  function pointingFromAttitude(A) {
    const { ra, dec } = vecToRadec(A[2]);
    const { west, south } = skyBasis(ra, dec);
    let roll = Math.atan2(dot(A[0], south), dot(A[0], west)) / DEG;
    if (roll < 0) roll += 360;
    return { ra, dec, roll };
  }

  function quatToMatrix(q) {
    const [q1, q2, q3, q4] = q;
    return [
      [q1 * q1 - q2 * q2 - q3 * q3 + q4 * q4, 2 * (q1 * q2 + q3 * q4), 2 * (q1 * q3 - q2 * q4)],
      [2 * (q1 * q2 - q3 * q4), -q1 * q1 + q2 * q2 - q3 * q3 + q4 * q4, 2 * (q2 * q3 + q1 * q4)],
      [2 * (q1 * q3 + q2 * q4), 2 * (q2 * q3 - q1 * q4), -q1 * q1 - q2 * q2 + q3 * q3 + q4 * q4]
    ];
  }

  /** Rotation angle (rad) of A_est * A_true^T, i.e. total attitude error. */
  function attitudeErrorAngle(Aest, Atrue) {
    const D = matMul(Aest, transpose(Atrue));
    const c = (D[0][0] + D[1][1] + D[2][2] - 1) / 2;
    // Stable small-angle form from the skew part.
    const s = 0.5 * Math.hypot(D[1][2] - D[2][1], D[2][0] - D[0][2], D[0][1] - D[1][0]);
    return Math.atan2(s, c);
  }

  /** Cross-boresight (pointing) and roll (about boresight) errors in rad. */
  function attitudeErrorComponents(Aest, Atrue) {
    const D = matMul(Aest, transpose(Atrue));
    // Small-angle error vector in the body frame: D ~ I - [theta x]
    const tx = 0.5 * (D[1][2] - D[2][1]);
    const ty = 0.5 * (D[2][0] - D[0][2]);
    const tz = 0.5 * (D[0][1] - D[1][0]);
    return {
      total: attitudeErrorAngle(Aest, Atrue),
      crossBoresight: angleBetween(Aest[2], Atrue[2]),
      roll: Math.abs(Math.asin(Math.max(-1, Math.min(1, tz)))),
      vector: [tx, ty, tz]
    };
  }

  /** Rotation matrix for rotation vector theta (axis * angle, rad), Rodrigues formula. */
  function rotationMatrix(theta) {
    const ang = norm(theta);
    if (ang < 1e-15) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const [x, y, z] = theta.map((t) => t / ang);
    const c = Math.cos(ang), s = Math.sin(ang), C = 1 - c;
    return [
      [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
      [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
      [z * x * C - y * s, z * y * C + x * s, c + z * z * C]
    ];
  }

  /**
   * Attitude after rotating for dt seconds at constant body angular rate
   * omega (rad/s, body frame). Inertial vectors seen from a body rotating
   * at omega obey db/dt = -omega x b, so A(t) = R(-omega t) A(0).
   */
  function propagateAttitude(A, omega, dt) {
    return matMul(rotationMatrix(omega.map((w) => -w * dt)), A);
  }

  /* ---------------------------------------------------------------------
     Catalog
     --------------------------------------------------------------------- */

  /**
   * Builds a working catalog from the flat STAR_CATALOG data.
   * Returns { hip, mag, ra, dec, vec: Float64Array(3n), count, names }.
   */
  function buildCatalog(data, maxMag = Infinity) {
    const S = data.STARS;
    const stride = data.stride || 4;
    const hip = [], mag = [], ra = [], dec = [];
    for (let i = 0; i < S.length; i += stride) {
      if (S[i + 3] > maxMag) continue;
      hip.push(S[i]); ra.push(S[i + 1]); dec.push(S[i + 2]); mag.push(S[i + 3]);
    }
    const n = hip.length;
    const vec = new Float64Array(n * 3);
    for (let i = 0; i < n; i++) {
      const v = radecToVec(ra[i], dec[i]);
      vec[i * 3] = v[0]; vec[i * 3 + 1] = v[1]; vec[i * 3 + 2] = v[2];
    }
    // Declination-sorted index for fast cone searches.
    const byDec = Int32Array.from({ length: n }, (_, i) => i).sort((p, q) => dec[p] - dec[q]);
    const decSorted = Float64Array.from(byDec, (i) => dec[i]);
    return { hip, mag, ra, dec, vec, count: n, names: data.NAMES || {}, byDec, decSorted };
  }

  /** Indices of catalog stars within `radius` (rad) of unit vector `center`. */
  function coneSearch(cat, center, radius) {
    const cosR = Math.cos(radius);
    const dec0 = Math.asin(Math.max(-1, Math.min(1, center[2]))) / DEG;
    const r = radius / DEG;
    const out = [];
    for (let k = lowerBound(cat.decSorted, dec0 - r); k < cat.count && cat.decSorted[k] <= dec0 + r; k++) {
      const i = cat.byDec[k];
      if (cat.vec[i * 3] * center[0] + cat.vec[i * 3 + 1] * center[1] + cat.vec[i * 3 + 2] * center[2] >= cosR) out.push(i);
    }
    return out;
  }

  const catVec = (cat, i) => [cat.vec[i * 3], cat.vec[i * 3 + 1], cat.vec[i * 3 + 2]];

  /* ---------------------------------------------------------------------
     Camera model (ideal pinhole)
     --------------------------------------------------------------------- */

  /**
   * Sensor/camera description. fovDeg is the full field of view across the
   * image width. Photometric model: a star of magnitude m deposits
   * zeroPointFlux * 10^(-0.4 m) * exposure photo-electrons, spread by a
   * Gaussian PSF of sigma psfSigma pixels.
   */
  function makeCamera(opts = {}) {
    const width = opts.width || 1024;
    const height = opts.height || width;
    const fovDeg = opts.fovDeg || 15;
    const focalPx = (width / 2) / Math.tan((fovDeg * DEG) / 2);
    return {
      width,
      height,
      fovDeg,
      focalPx,
      cx: width / 2,
      cy: height / 2,
      psfSigma: opts.psfSigma ?? 1.0,
      exposure: opts.exposure ?? 0.1, // seconds
      zeroPointFlux: opts.zeroPointFlux ?? 7.5e6, // e-/s for V = 0
      background: opts.background ?? 50, // e- per pixel (sky + dark current)
      readNoise: opts.readNoise ?? 10, // e- rms
      fullWell: opts.fullWell ?? 20000, // e-
      hotPixels: opts.hotPixels ?? 0
    };
  }

  /** Pixel scale at the image centre, arcsec per pixel. */
  function pixelScaleArcsec(cam) {
    return Math.atan(1 / cam.focalPx) / ARCSEC;
  }

  /** Half-angle of the cone circumscribing the detector (rad). */
  function fovRadius(cam) {
    return Math.atan(Math.hypot(cam.width / 2, cam.height / 2) / cam.focalPx);
  }

  /** Body-frame unit vector -> continuous pixel coordinates (null if behind). */
  function project(cam, b) {
    if (b[2] <= 0) return null;
    return {
      u: cam.cx + cam.focalPx * b[0] / b[2],
      v: cam.cy + cam.focalPx * b[1] / b[2]
    };
  }

  /** Continuous pixel coordinates -> body-frame unit vector. */
  function unproject(cam, u, v) {
    return normalize([(u - cam.cx) / cam.focalPx, (v - cam.cy) / cam.focalPx, 1]);
  }

  /** Catalog stars that fall on the detector for attitude A. */
  function starsInView(cat, cam, A, margin = 0) {
    const out = [];
    for (const i of coneSearch(cat, A[2], fovRadius(cam) + 0.01)) {
      const r = catVec(cat, i);
      const p = project(cam, matVec(A, r));
      if (!p) continue;
      if (p.u < -margin || p.v < -margin || p.u >= cam.width + margin || p.v >= cam.height + margin) continue;
      out.push({ index: i, u: p.u, v: p.v, mag: cat.mag[i] });
    }
    return out;
  }

  /* ---------------------------------------------------------------------
     Synthetic image generation
     --------------------------------------------------------------------- */

  /** Deterministic PRNG (mulberry32) so tests and Monte Carlo runs are reproducible. */
  function makeRng(seed = 1) {
    let a = seed >>> 0;
    const rng = () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    let spare = null;
    rng.gauss = () => {
      if (spare !== null) { const s = spare; spare = null; return s; }
      let u = 0;
      while (u === 0) u = rng();
      const v = rng();
      const m = Math.sqrt(-2 * Math.log(u));
      spare = m * Math.sin(2 * Math.PI * v);
      return m * Math.cos(2 * Math.PI * v);
    };
    return rng;
  }

  // Abramowitz & Stegun 7.1.26 (|error| < 1.5e-7)
  function erf(x) {
    const s = x < 0 ? -1 : 1;
    x = Math.abs(x);
    const t = 1 / (1 + 0.3275911 * x);
    const y = 1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * Math.exp(-x * x);
    return s * y;
  }

  /**
   * Renders a noisy sensor frame (Float32Array of electrons, row-major).
   * The PSF is integrated exactly over each pixel (erf differences) so the
   * rendered light distribution has no sampling bias.
   *
   * Motion blur: if motion.omega (body angular rate, rad/s) is non-zero, the
   * attitude A is taken as the attitude at MID-exposure and every star is
   * rendered as a streak by summing the PSF at K sub-exposure positions
   * t in (-T/2, T/2), with K chosen so successive positions are <= 0.25 px
   * apart (the sum is then indistinguishable from the continuous streak).
   */
  function renderImage(cat, cam, A, rng = makeRng(1), motion = {}) {
    const W = cam.width, H = cam.height;
    const img = new Float32Array(W * H);
    const sig = cam.psfSigma;
    const rad = Math.ceil(sig * 4);
    const k = 1 / (Math.SQRT2 * sig);
    const omega = motion.omega || [0, 0, 0];
    const T = cam.exposure;
    const rate = norm(omega);
    // Upper bound of the image-plane travel of any star during the exposure.
    const fov = fovRadius(cam);
    const maxTravelPx = rate * T * cam.focalPx / Math.pow(Math.cos(fov), 2);
    const stars = starsInView(cat, cam, A, rad + maxTravelPx);

    const n = 2 * rad + 1;
    const ex = new Float64Array(n + 1);
    const ey = new Float64Array(n + 1);
    const deposit = (u, v, flux) => {
      const i0 = Math.floor(u) - rad;
      const j0 = Math.floor(v) - rad;
      for (let t = 0; t <= n; t++) {
        ex[t] = erf((i0 + t - u) * k);
        ey[t] = erf((j0 + t - v) * k);
      }
      for (let jj = 0; jj < n; jj++) {
        const j = j0 + jj;
        if (j < 0 || j >= H) continue;
        const fy = 0.5 * (ey[jj + 1] - ey[jj]);
        for (let ii = 0; ii < n; ii++) {
          const i = i0 + ii;
          if (i < 0 || i >= W) continue;
          img[j * W + i] += flux * fy * 0.5 * (ex[ii + 1] - ex[ii]);
        }
      }
    };

    const A0 = rate > 0 ? propagateAttitude(A, omega, -T / 2) : A;
    const A1 = rate > 0 ? propagateAttitude(A, omega, T / 2) : A;
    for (const s of stars) {
      const flux = cam.zeroPointFlux * Math.pow(10, -0.4 * s.mag) * cam.exposure;
      if (rate === 0) { deposit(s.u, s.v, flux); s.streakPx = 0; continue; }
      const r = catVec(cat, s.index);
      const p0 = project(cam, matVec(A0, r));
      const p1 = project(cam, matVec(A1, r));
      const len = p0 && p1 ? Math.hypot(p1.u - p0.u, p1.v - p0.v) : 0;
      s.streakPx = len;
      const K = Math.max(1, Math.ceil(len / 0.25));
      for (let q = 0; q < K; q++) {
        const t = T * ((q + 0.5) / K - 0.5);
        const p = project(cam, matVec(propagateAttitude(A, omega, t), r));
        if (p) deposit(p.u, p.v, flux / K);
      }
    }

    // Shot noise (Gaussian approximation of Poisson), background, read noise.
    const bg = cam.background;
    const rn2 = cam.readNoise * cam.readNoise;
    for (let p = 0; p < img.length; p++) {
      const sgl = img[p] + bg;
      let val = sgl + Math.sqrt(sgl + rn2) * rng.gauss();
      if (val < 0) val = 0;
      if (val > cam.fullWell) val = cam.fullWell;
      img[p] = val;
    }

    // Hot pixels: single saturated-ish pixels that must not be mistaken for stars.
    for (let h = 0; h < cam.hotPixels; h++) {
      const p = Math.floor(rng() * img.length);
      img[p] = Math.min(cam.fullWell, img[p] + 2000 + rng() * 8000);
    }

    return { image: img, truthStars: stars };
  }

  /* ---------------------------------------------------------------------
     Centroid detection
     --------------------------------------------------------------------- */

  /**
   * Detects star spots: robust background/noise estimate (median + MAD on a
   * pixel subsample), k-sigma threshold, 8-connected blob labelling, then a
   * background-subtracted, intensity-weighted centroid in a window around
   * each blob's peak. Blobs smaller than minPixels (hot pixels, cosmic rays)
   * are rejected.
   */
  /**
   * Systematic centroid-error floor (px), added in quadrature to the
   * photon-noise sigma. Chosen by benchmark: 0.02 px minimises the static
   * roll-error tail (p95 10.0" -> 6.7") while keeping the benefit of
   * down-weighting long, faint streaks.
   */
  const SYSTEMATIC_SIGMA_PX = 0.02;

  /** Robust background (median) and noise (1.4826 MAD) from a ~20k pixel subsample. */
  function estimateBackground(img) {
    const sample = [];
    const stepS = Math.max(1, Math.floor(img.length / 20000));
    for (let p = 0; p < img.length; p += stepS) sample.push(img[p]);
    sample.sort((a, b) => a - b);
    const background = sample[sample.length >> 1];
    const dev = sample.map((v) => Math.abs(v - background)).sort((a, b) => a - b);
    return { background, noise: Math.max(1e-6, 1.4826 * dev[dev.length >> 1]) };
  }

  function detectStars(input, W, H, opts = {}) {
    // Work on a copy so the caller's frame (e.g. for display) is untouched.
    let img = opts.inPlace ? input : Float32Array.from(input);
    const kSigma = opts.kSigma ?? 5;
    const minPixels = opts.minPixels ?? 3;
    const maxStars = opts.maxStars ?? 30;
    const win = opts.window ?? 3;
    const edgeMargin = opts.edgeMargin ?? win + 1;
    // Saturation level: given by the caller, or inferred from the frame
    // (clipped pixels all hold exactly the full-well value, so a maximum
    // shared by >= 2 pixels is the saturation level).
    let saturationLevel = opts.saturationLevel;
    if (saturationLevel === undefined) {
      let mx = -Infinity, cnt = 0;
      for (let p = 0; p < input.length; p++) {
        const v = input[p];
        if (v > mx) { mx = v; cnt = 1; } else if (v === mx) cnt++;
      }
      saturationLevel = cnt >= 2 ? mx : Infinity;
    }
    const saturatedSigmaPx = opts.saturatedSigmaPx ?? 0.15;
    const systematicSigmaPx = opts.systematicSigmaPx ?? SYSTEMATIC_SIGMA_PX;

    const { background: median, noise: sigma } = estimateBackground(img);
    const thr = median + kSigma * sigma;

    // Hot pixel / cosmic-ray suppression: a pixel far brighter than all 8
    // neighbours cannot be a star (the optics spread every star over several
    // pixels), so replace it by the median of its neighbours. Done before
    // labelling so a spike next to a real star cannot hijack its centroid.
    const spikeRatio = opts.spikeRatio ?? 3;
    let cleaned = 0;
    const nb = new Float32Array(8);
    for (let y = 1; y < H - 1; y++) {
      for (let x = 1; x < W - 1; x++) {
        const p = y * W + x;
        const v = img[p] - median;
        if (v <= kSigma * sigma) continue;
        let k = 0, maxN = -Infinity;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          if (!dx && !dy) continue;
          const nv = img[p + dy * W + dx];
          nb[k++] = nv;
          if (nv > maxN) maxN = nv;
        }
        if (v > spikeRatio * Math.max(maxN - median, kSigma * sigma)) {
          nb.sort();
          img[p] = 0.5 * (nb[3] + nb[4]);
          cleaned++;
        }
      }
    }

    const visited = new Uint8Array(W * H);
    const stack = new Int32Array(W * H);
    const blobs = [];
    for (let p = 0; p < img.length; p++) {
      if (visited[p] || img[p] <= thr) continue;
      let sp = 0, count = 0, peak = p, flux = 0;
      let minX = W, maxX = -1, minY = H, maxY = -1;
      let sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
      stack[sp++] = p;
      visited[p] = 1;
      while (sp > 0) {
        const q = stack[--sp];
        count++;
        flux += img[q] - median;
        if (img[q] > img[peak]) peak = q;
        const qx = q % W, qy = (q - qx) / W;
        if (qx < minX) minX = qx; if (qx > maxX) maxX = qx;
        if (qy < minY) minY = qy; if (qy > maxY) maxY = qy;
        sx += qx; sy += qy; sxx += qx * qx; syy += qy * qy; sxy += qx * qy;
        for (let dy = -1; dy <= 1; dy++) {
          const ny = qy + dy;
          if (ny < 0 || ny >= H) continue;
          for (let dx = -1; dx <= 1; dx++) {
            const nx = qx + dx;
            if (nx < 0 || nx >= W) continue;
            const r = ny * W + nx;
            if (!visited[r] && img[r] > thr) { visited[r] = 1; stack[sp++] = r; }
          }
        }
      }
      if (count < minPixels) continue;
      // Streak length from the second moments of the blob's pixel set: a
      // line of length L blurred by the PSF has variance L^2/12 + s^2 along
      // the line and s^2 across it, so L ~ sqrt(12 (l1 - l2)) with l1 >= l2
      // the eigenvalues. Round spots give ~0 however bright (large) they
      // are, and the estimate does not depend on the streak direction.
      const mx = sx / count, my = sy / count;
      const cxx = sxx / count - mx * mx, cyy = syy / count - my * my, cxy = sxy / count - mx * my;
      const dl = Math.sqrt(Math.max(0, (cxx - cyy) * (cxx - cyy) + 4 * cxy * cxy)); // l1 - l2
      blobs.push({ peak, flux, pixels: count, minX, maxX, minY, maxY, lengthPx: Math.sqrt(12 * dl) });
    }

    blobs.sort((a, b) => b.flux - a.flux);

    // Streak-fragment rejection. Under motion blur a faint streak can drop
    // below the threshold part-way and break into short fragments whose
    // centroids sit several pixels from the star's mid-exposure position.
    // Worse, the fragments of different stars can be displaced the same way,
    // so together they form a translated copy of the true pattern that
    // identifies "correctly" but yields an attitude off by the displacement
    // (observed: 0.2 deg at 6 deg/s). Bright stars always show the full
    // streak, so their median above-threshold length estimates the streak
    // length of this frame; when that is clearly elongated, blobs shorter
    // than fragmentRatio of it are not used.
    let streakPx = 0;
    const bright = blobs.slice(0, 5).map((b) => b.lengthPx).sort((a, b) => a - b);
    if (bright.length >= 3) streakPx = bright[bright.length >> 1];
    const fragmentRatio = opts.fragmentRatio ?? 0.6;
    const streakFilter = streakPx > 2 * win;
    const usable = streakFilter ? blobs.filter((b) => b.lengthPx >= fragmentRatio * streakPx) : blobs;

    const out = [];
    for (const b of usable.slice(0, maxStars)) {
      const px = b.peak % W, py = (b.peak - px) / W;
      // Centroid window: (2*win+1)^2 around the peak, grown to cover the
      // whole blob (+1 px) so motion-blurred streaks are measured in full.
      // (A wider margin was tested and is worse: it adds more background
      // noise than it recovers streak-end flux.) For compact spots this is
      // exactly the 7x7 peak window.
      const m = 1;
      const x0 = Math.min(px - win, b.minX - m), x1 = Math.max(px + win, b.maxX + m);
      const y0 = Math.min(py - win, b.minY - m), y1 = Math.max(py + win, b.maxY + m);
      // Spots whose centroid window is cut by the detector edge have a
      // truncated PSF and a biased centroid (pulled inward by up to ~0.5 px),
      // so they are not used, as on real trackers.
      const pad = edgeMargin - win;
      if (x0 < pad || y0 < pad || x1 > W - 1 - pad || y1 > H - 1 - pad) continue;
      let sw = 0, su = 0, sv = 0;
      for (let y = y0; y <= y1; y++) {
        for (let x = x0; x <= x1; x++) {
          const w = img[y * W + x] - median;
          if (w <= 0) continue;
          sw += w; su += w * (x + 0.5); sv += w * (y + 0.5);
        }
      }
      if (sw <= 0) continue;
      const u = su / sw, v = sv / sw;
      // Centroid uncertainty by error propagation: each pixel contributes
      // variance (background/read noise + its own shot noise) times its
      // squared lever arm to the weighted mean. Streaks get a large
      // along-track sigma because their light is spread over many noisy
      // pixels; saturated spots get a floor because their flat cores bias
      // the centroid beyond what photon statistics predict.
      const nv = sigma * sigma;
      let vu = 0, vv = 0, peakVal = 0;
      for (let y = y0; y <= y1; y++) {
        for (let x = x0; x <= x1; x++) {
          const val = img[y * W + x];
          if (val > peakVal) peakVal = val;
          const w = val - median;
          if (w <= 0) continue;
          const pv = nv + w;
          vu += pv * (x + 0.5 - u) ** 2;
          vv += pv * (y + 0.5 - v) ** 2;
        }
      }
      // Photon/read-noise term plus a systematic floor (blends with faint
      // neighbours, window truncation): without the floor the brightest
      // stars (photon sigma ~0.005 px) get ~40x the weight of faint ones and
      // their real ~0.01-0.02 px errors dominate the roll tail.
      let sigmaPx = Math.hypot(Math.sqrt((vu + vv) / (2 * sw * sw)), systematicSigmaPx);
      const saturated = peakVal >= 0.98 * saturationLevel;
      if (saturated) sigmaPx = Math.max(sigmaPx, saturatedSigmaPx);
      out.push({
        u, v, flux: b.flux, pixels: b.pixels, sigmaPx, saturated,
        lengthPx: b.lengthPx
      });
    }
    return {
      stars: out, background: median, noise: sigma, threshold: thr, hotPixelsRemoved: cleaned,
      streakPx, fragmentsRejected: blobs.length - usable.length
    };
  }

  /* ---------------------------------------------------------------------
     Star pair database for lost-in-space identification
     --------------------------------------------------------------------- */

  /**
   * All catalog pairs closer than maxAngle (rad), stored k-vector style:
   * pairs are bucketed by angular distance into `bins` equal-width bins
   * (two passes, typed arrays only), so a range query touches only the few
   * bins overlapping [d - tol, d + tol]. Memory is 16 bytes per pair.
   */
  function buildPairDatabase(cat, maxAngle, bins = 4096) {
    const cosMax = Math.cos(maxAngle);
    const n = cat.count;
    const V = cat.vec;
    const binOf = (ang) => Math.min(bins - 1, Math.floor(ang / maxAngle * bins));
    const pairAngle = (i, j) => {
      const ax = V[i * 3], ay = V[i * 3 + 1], az = V[i * 3 + 2];
      const bx = V[j * 3], by = V[j * 3 + 1], bz = V[j * 3 + 2];
      const cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx;
      return Math.atan2(Math.sqrt(cx * cx + cy * cy + cz * cz), ax * bx + ay * by + az * bz);
    };
    // Cone-search neighbours with j > i using the declination index.
    const forEachPair = (fn) => {
      for (let i = 0; i < n; i++) {
        for (const j of coneSearch(cat, catVec(cat, i), maxAngle)) {
          if (j > i) fn(i, j);
        }
      }
    };

    const start = new Int32Array(bins + 1);
    forEachPair((i, j) => { start[binOf(pairAngle(i, j)) + 1]++; });
    for (let k = 0; k < bins; k++) start[k + 1] += start[k];
    const count = start[bins];
    const angle = new Float64Array(count);
    const a = new Int32Array(count);
    const b = new Int32Array(count);
    const fill = start.slice(0, bins);
    forEachPair((i, j) => {
      const ang = pairAngle(i, j);
      const slot = fill[binOf(ang)]++;
      angle[slot] = ang; a[slot] = i; b[slot] = j;
    });
    return { angle, a, b, start, bins, count, maxAngle, cosMax };
  }

  function lowerBound(arr, x) {
    let lo = 0, hi = arr.length;
    while (lo < hi) { const mid = (lo + hi) >> 1; if (arr[mid] < x) lo = mid + 1; else hi = mid; }
    return lo;
  }

  /** Indices of catalog pairs with angular distance in [d - tol, d + tol]. */
  function pairsInRange(db, d, tol) {
    const out = [];
    if (d - tol > db.maxAngle) return out;
    const k0 = Math.max(0, Math.floor((d - tol) / db.maxAngle * db.bins));
    const k1 = Math.min(db.bins - 1, Math.floor((d + tol) / db.maxAngle * db.bins));
    for (let k = db.start[k0]; k < db.start[k1 + 1]; k++) {
      if (Math.abs(db.angle[k] - d) <= tol) out.push(k);
    }
    return out;
  }

  /* ---------------------------------------------------------------------
     Attitude determination: Davenport q-method
     --------------------------------------------------------------------- */

  /** Eigen-decomposition of a symmetric 4x4 matrix (cyclic Jacobi rotations). */
  function symmetricEigen4(M) {
    const a = M.map((r) => r.slice());
    const V = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
    for (let sweep = 0; sweep < 60; sweep++) {
      let off = 0;
      for (let p = 0; p < 4; p++) for (let q = p + 1; q < 4; q++) off += a[p][q] * a[p][q];
      if (off < 1e-30) break;
      for (let p = 0; p < 4; p++) {
        for (let q = p + 1; q < 4; q++) {
          if (Math.abs(a[p][q]) < 1e-300) continue;
          const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
          const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
          const c = 1 / Math.sqrt(t * t + 1);
          const s = t * c;
          for (let k = 0; k < 4; k++) {
            const akp = a[k][p], akq = a[k][q];
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
          }
          for (let k = 0; k < 4; k++) {
            const apk = a[p][k], aqk = a[q][k];
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
          }
          for (let k = 0; k < 4; k++) {
            const vkp = V[k][p], vkq = V[k][q];
            V[k][p] = c * vkp - s * vkq;
            V[k][q] = s * vkp + c * vkq;
          }
        }
      }
    }
    return { values: [a[0][0], a[1][1], a[2][2], a[3][3]], vectors: V };
  }

  /**
   * Optimal attitude (Wahba's problem) from body vectors b_i and reference
   * vectors r_i with weights w_i, via Davenport's q-method.
   * Returns { A, q, loss }.
   */
  function solveWahba(bodyVecs, refVecs, weights) {
    const B = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    let wsum = 0;
    for (let i = 0; i < bodyVecs.length; i++) {
      const w = weights ? weights[i] : 1;
      wsum += w;
      const b = bodyVecs[i], r = refVecs[i];
      for (let m = 0; m < 3; m++) for (let n = 0; n < 3; n++) B[m][n] += w * b[m] * r[n];
    }
    const sigma = B[0][0] + B[1][1] + B[2][2];
    const z = [B[1][2] - B[2][1], B[2][0] - B[0][2], B[0][1] - B[1][0]];
    const K = [
      [2 * B[0][0] - sigma, B[0][1] + B[1][0], B[0][2] + B[2][0], z[0]],
      [B[1][0] + B[0][1], 2 * B[1][1] - sigma, B[1][2] + B[2][1], z[1]],
      [B[2][0] + B[0][2], B[2][1] + B[1][2], 2 * B[2][2] - sigma, z[2]],
      [z[0], z[1], z[2], sigma]
    ];
    const { values, vectors } = symmetricEigen4(K);
    let best = 0;
    for (let i = 1; i < 4; i++) if (values[i] > values[best]) best = i;
    let q = [vectors[0][best], vectors[1][best], vectors[2][best], vectors[3][best]];
    const qn = Math.hypot(...q);
    q = q.map((x) => x / qn);
    if (q[3] < 0) q = q.map((x) => -x);
    return { A: quatToMatrix(q), q, loss: wsum - values[best] };
  }

  /* ---------------------------------------------------------------------
     Lost-in-space identification (triangle hypothesis + full-frame verify)
     --------------------------------------------------------------------- */

  /**
   * Identifies detected stars against the catalog and estimates attitude.
   *
   * 1. For triangles of the brightest detections (brightest first), look up
   *    catalog pairs matching each side's angular length within tolerance.
   * 2. Keep catalog triangles whose three sides all match and whose
   *    handedness (sign of the triple product) agrees (rejects mirrors).
   * 3. For each hypothesis solve attitude from the 3 stars, project every
   *    catalog star and match remaining detections by nearest neighbour.
   * 4. Accept the first hypothesis that verifies acceptMatches (5) stars, or
   *    otherwise the best one if it reaches minMatches; then refine the
   *    attitude with outlier rejection (see finalize).
   */
  function identify(detections, cam, cat, db, opts = {}) {
    const scale = Math.atan(1 / cam.focalPx);
    const tol = opts.tolerance ?? 3 * scale; // angular tolerance (rad)
    const matchRadiusPx = opts.matchRadiusPx ?? 1.5;
    const maxTriStars = Math.min(opts.maxTriangleStars ?? 8, detections.length);
    // With thousands of hypotheses tested, 4 verified stars can occur by
    // chance (e.g. a mirrored field); 5 within 1.5 px practically cannot.
    const minMatches = opts.minMatches ?? 5;
    const maxResidualPx = opts.maxResidualPx ?? 0.6;
    const maxHypotheses = opts.maxHypotheses ?? 4000;
    // A wrong triangle hypothesis almost never verifies more than its own 3
    // stars plus a chance coincidence, so 5 verified stars is decisive.
    const acceptMatches = Math.max(minMatches, opts.acceptMatches ?? 5);

    const body = detections.map((d) => unproject(cam, d.u, d.v));
    body.sigmaPx = detections.map((d) => d.sigmaPx ?? DEFAULT_SIGMA_PX);
    const nCat = cat.count;
    const result = { ok: false, matches: [], hypothesesTested: 0, trianglesTried: 0 };
    if (detections.length < 3) { result.reason = 'too few stars'; return result; }

    // Triangles ordered so those built from the brightest stars come first.
    const tris = [];
    for (let i = 0; i < maxTriStars; i++)
      for (let j = i + 1; j < maxTriStars; j++)
        for (let k = j + 1; k < maxTriStars; k++) tris.push([i, j, k]);
    tris.sort((p, q) => (p[0] + p[1] + p[2]) - (q[0] + q[1] + q[2]) || p[2] - q[2]);

    let best = null;

    const verify = (A) => matchToPrediction(detections, cam, cat, A, matchRadiusPx);

    for (const [i, j, k] of tris) {
      result.trianglesTried++;
      const dij = angleBetween(body[i], body[j]);
      const dik = angleBetween(body[i], body[k]);
      const djk = angleBetween(body[j], body[k]);
      if (Math.min(dij, dik, djk) < 4 * tol) continue; // too ambiguous
      if (Math.max(dij, dik, djk) > db.maxAngle) continue;
      const handed = Math.sign(dot(cross(body[i], body[j]), body[k]));

      // Local indexes for the two other sides: star -> partners (side ik)
      // and a hash set of unordered pairs (side jk).
      const ik = new Map();
      for (const p of pairsInRange(db, dik, tol)) {
        const u = db.a[p], v = db.b[p];
        (ik.get(u) || ik.set(u, []).get(u)).push(v);
        (ik.get(v) || ik.set(v, []).get(v)).push(u);
      }
      if (ik.size === 0) continue;
      const jk = new Set();
      for (const p of pairsInRange(db, djk, tol)) {
        const u = db.a[p], v = db.b[p];
        jk.add(u < v ? u * nCat + v : v * nCat + u);
      }
      if (jk.size === 0) continue;

      for (const p of pairsInRange(db, dij, tol)) {
        for (const [a, b] of [[db.a[p], db.b[p]], [db.b[p], db.a[p]]]) {
          const partners = ik.get(a);
          if (!partners) continue;
          for (const c of partners) {
            if (c === b || !jk.has(b < c ? b * nCat + c : c * nCat + b)) continue;
            const ra = catVec(cat, a), rb = catVec(cat, b), rc = catVec(cat, c);
            if (Math.sign(dot(cross(ra, rb), rc)) !== handed) continue;

            result.hypothesesTested++;
            const sol = solveWahba([body[i], body[j], body[k]], [ra, rb, rc]);
            const matches = verify(sol.A);
            if (!best || matches.length > best.matches.length) best = { matches, A: sol.A };
            // Early exit: hypothesis explains (almost) every detection.
            if (matches.length >= acceptMatches) {
              return finalize(best, result, body, cat, cam, minMatches, maxResidualPx);
            }
            if (result.hypothesesTested >= maxHypotheses) {
              return finalize(best, result, body, cat, cam, minMatches, maxResidualPx);
            }
          }
        }
      }
    }
    return finalize(best, result, body, cat, cam, minMatches, maxResidualPx);
  }

  /**
   * Pairs detections with catalog stars projected through attitude A:
   * each detection takes its nearest not-yet-used projected star within
   * max(radiusPx, sigmaScale * sigma_i), capped at maxRadiusPx. The
   * per-star term widens the gate only for poorly measured detections
   * (long, faint streaks), so compact stars keep the tight 1.5 px gate that
   * makes chance coincidences negligible. Used for hypothesis verification
   * (lost-in-space) and for tracking-mode association.
   */
  /** Centroid sigma assumed for detections that carry no estimate (e.g. tests). */
  const DEFAULT_SIGMA_PX = 0.05;

  /**
   * Optional scale factor on the centroid sigmas used for the attitude
   * covariance. With the systematic floor (SYSTEMATIC_SIGMA_PX) included in
   * every sigma, the covariance is already consistent with the measured
   * errors (error/sigma medians 0.5-0.7 vs 0.67 ideal for roll, <= 2 % above
   * 3 sigma; tools/benchmark_star_tracker.js), so no inflation is applied.
   */
  const SIGMA_INFLATION = 1.0;

  /**
   * Attitude error covariance (QUEST / Shuster): for unit body vectors b_i
   * with angular measurement sigmas s_i (rad),
   *   P = ( sum_i (I - b_i b_i^T) / s_i^2 )^-1
   * expressed in the body frame (small-angle error vector [tx, ty, tz]).
   * Returns P plus the 1-sigma cross-boresight (about X and Y) and roll
   * (about Z, the boresight) uncertainties in radians.
   */
  function attitudeCovariance(bodyVecs, sigmas) {
    const M = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < bodyVecs.length; i++) {
      const b = bodyVecs[i], w = 1 / (sigmas[i] * sigmas[i]);
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) M[r][c] += w * ((r === c ? 1 : 0) - b[r] * b[c]);
    }
    const [a, bb, c] = M[0], [d, e, f] = M[1], [g, h, k] = M[2];
    const det = a * (e * k - f * h) - bb * (d * k - f * g) + c * (d * h - e * g);
    const P = [
      [(e * k - f * h) / det, (c * h - bb * k) / det, (bb * f - c * e) / det],
      [(f * g - d * k) / det, (a * k - c * g) / det, (c * d - a * f) / det],
      [(d * h - e * g) / det, (bb * g - a * h) / det, (a * e - bb * d) / det]
    ];
    return {
      P,
      sigmaCrossBoresight: Math.sqrt(P[0][0] + P[1][1]),
      sigmaRoll: Math.sqrt(P[2][2])
    };
  }

  function matchToPrediction(detections, cam, cat, A, radiusPx, sigmaScale = 4, maxRadiusPx = 6) {
    const matches = [];
    const used = new Set();
    const cand = [];
    for (const c of coneSearch(cat, A[2], fovRadius(cam) + 0.01)) {
      const p = project(cam, matVec(A, catVec(cat, c)));
      if (!p || p.u < -2 || p.v < -2 || p.u > cam.width + 2 || p.v > cam.height + 2) continue;
      cand.push({ c, u: p.u, v: p.v });
    }
    for (let d = 0; d < detections.length; d++) {
      const sig = detections[d].sigmaPx ?? DEFAULT_SIGMA_PX;
      let bestC = -1, bestD = Math.max(radiusPx, Math.min(maxRadiusPx, sigmaScale * sig));
      for (const p of cand) {
        const dist = Math.hypot(p.u - detections[d].u, p.v - detections[d].v);
        if (dist < bestD && !used.has(p.c)) { bestD = dist; bestC = p.c; }
      }
      if (bestC >= 0) { used.add(bestC); matches.push({ det: d, cat: bestC, residualPx: bestD }); }
    }
    return matches;
  }

  /**
   * Tracking mode (region-of-interest centroiding), as used by real star
   * trackers once the attitude is known.
   *
   * Instead of searching the whole frame for blobs, the catalog stars are
   * projected through the PREDICTED attitude Apred (the previous solution
   * propagated with the gyro rate) and each star is measured in a small
   * window around its predicted motion-blur streak:
   *
   *   - the streak end points are the projections at t = -T/2 and +T/2 using
   *     the body rate omega, so the window always contains the whole streak;
   *   - the centroid uses ALL window pixels, background-subtracted without
   *     any threshold, so a faint streak that is broken into fragments (or
   *     never crosses the blob threshold at all) is still measured with its
   *     full flux; this is what lets tracking work at rates where
   *     lost-in-space detection fails;
   *   - a window is used only if its SNR >= minSnr; its centroid sigma is
   *     propagated from the pixel noise;
   *   - identities are known from the prediction, so there is no
   *     combinatorial search and nothing to mis-associate.
   *
   * The attitude is then solved with the same weighted q-method, outlier
   * rejection and residual check as lost-in-space (finalize). If the
   * prediction is wrong by more than the window margin the stars fall
   * outside their windows: too few windows pass the SNR test, or the fit is
   * inconsistent, and tracking reports failure instead of a wrong attitude;
   * the caller then falls back to lost-in-space identification.
   */
  function track(image, cam, cat, Apred, opts = {}) {
    const W = cam.width, H = cam.height;
    const omega = opts.omega || [0, 0, 0];
    const T = cam.exposure;
    const margin = opts.windowMarginPx ?? 5;
    const refineMargin = opts.refineMarginPx ?? Math.ceil(3 * cam.psfSigma);
    const refinePositiveOnly = opts.refinePositiveOnly ?? false;
    const saturatedSigmaPx = opts.saturatedSigmaPx ?? 0.15;
    const minSnr = opts.minSnr ?? 6;
    const maxWindows = opts.maxWindows ?? 25;
    const minMatches = opts.minMatches ?? 4;
    const maxResidualPx = opts.maxResidualPx ?? 0.6;
    const { background: bg, noise } = opts.background !== undefined
      ? { background: opts.background, noise: opts.noise }
      : estimateBackground(image);
    const nv = noise * noise;
    const result = { ok: false, matches: [], mode: 'track', windows: [] };

    const Am = propagateAttitude(Apred, omega, -T / 2);
    const Ap = propagateAttitude(Apred, omega, T / 2);
    const preds = [];
    for (const c of coneSearch(cat, Apred[2], fovRadius(cam) + 0.02)) {
      const r = catVec(cat, c);
      const p0 = project(cam, matVec(Am, r));
      const p1 = project(cam, matVec(Ap, r));
      if (!p0 || !p1) continue;
      const x0 = Math.floor(Math.min(p0.u, p1.u) - margin), x1 = Math.ceil(Math.max(p0.u, p1.u) + margin);
      const y0 = Math.floor(Math.min(p0.v, p1.v) - margin), y1 = Math.ceil(Math.max(p0.v, p1.v) + margin);
      if (x0 < 1 || y0 < 1 || x1 > W - 2 || y1 > H - 2) continue; // window must lie on the detector
      preds.push({ c, x0, x1, y0, y1, mag: cat.mag[c], du: (p1.u - p0.u) / 2, dv: (p1.v - p0.v) / 2 });
    }
    preds.sort((a, b) => a.mag - b.mag);

    // Background-subtracted, unthresholded centroid of a window.
    const measure = (x0, x1, y0, y1, positiveOnly = false) => {
      let F = 0, su = 0, sv = 0, npix = 0;
      for (let y = y0; y <= y1; y++) {
        for (let x = x0; x <= x1; x++) {
          const e = image[y * W + x] - bg;
          npix++;
          if (positiveOnly && e <= 0) continue;
          F += e; su += e * (x + 0.5); sv += e * (y + 0.5);
        }
      }
      return { F, u: su / F, v: sv / F, npix };
    };

    const dets = [];
    const matches = [];
    for (const w of preds.slice(0, maxWindows)) {
      // Stage 1: acquisition window (predicted streak + prediction margin).
      let m = measure(w.x0, w.x1, w.y0, w.y1);
      let win = [w.x0, w.x1, w.y0, w.y1];
      const snr1 = m.F / Math.sqrt(m.npix * nv + Math.max(m.F, 0));
      if (!(snr1 >= minSnr)) {
        result.windows.push({ cat: w.c, x0: w.x0, x1: w.x1, y0: w.y0, y1: w.y1, snr: snr1 });
        continue;
      }
      // Stage 2: re-centre a tight window (streak extent + refineMargin,
      // i.e. 3 sigma of the PSF) on the measured centroid and iterate. This
      // removes the background pixels that the prediction margin added,
      // and makes the result independent of the prediction error.
      for (let it = 0; it < 2; it++) {
        const x0 = Math.floor(m.u - Math.abs(w.du) - refineMargin), x1 = Math.ceil(m.u + Math.abs(w.du) + refineMargin);
        const y0 = Math.floor(m.v - Math.abs(w.dv) - refineMargin), y1 = Math.ceil(m.v + Math.abs(w.dv) + refineMargin);
        if (x0 < 1 || y0 < 1 || x1 > W - 2 || y1 > H - 2) break;
        const m2 = measure(x0, x1, y0, y1, refinePositiveOnly);
        if (!(m2.F > 0)) break;
        m = m2;
        win = [x0, x1, y0, y1];
      }
      const snr = m.F / Math.sqrt(m.npix * nv + Math.max(m.F, 0));
      result.windows.push({ cat: w.c, x0: win[0], x1: win[1], y0: win[2], y1: win[3], snr });
      if (!(snr >= minSnr)) continue;
      let vu = 0, vv = 0, peakVal = 0;
      for (let y = win[2]; y <= win[3]; y++) {
        for (let x = win[0]; x <= win[1]; x++) {
          const val = image[y * W + x];
          if (val > peakVal) peakVal = val;
          const pv = nv + Math.max(0, val - bg);
          vu += pv * (x + 0.5 - m.u) ** 2;
          vv += pv * (y + 0.5 - m.v) ** 2;
        }
      }
      let sigmaPx = Math.hypot(Math.sqrt((vu + vv) / (2 * m.F * m.F)), SYSTEMATIC_SIGMA_PX);
      // Same saturation floor as detectStars: flat saturated cores bias the
      // centroid beyond the photon-noise estimate.
      if (peakVal >= 0.98 * cam.fullWell) sigmaPx = Math.max(sigmaPx, saturatedSigmaPx);
      matches.push({ det: dets.length, cat: w.c });
      dets.push({ u: m.u, v: m.v, flux: m.F, snr, sigmaPx, window: win, cat: w.c });
    }
    result.detections = dets;
    if (matches.length < minMatches) {
      result.reason = `only ${matches.length} stars with SNR >= ${minSnr} in predicted windows`;
      result.matches = matches;
      return result;
    }
    const body = dets.map((d) => unproject(cam, d.u, d.v));
    body.sigmaPx = dets.map((d) => d.sigmaPx);
    return finalize({ matches, A: Apred }, result, body, cat, cam, minMatches, maxResidualPx,
      { minInliers: Math.min(4, minMatches) });
  }

  /**
   * Refines the best hypothesis with all verified stars and checks that the
   * final fit is consistent with the centroid noise.
   *
   * Weighting: each star enters the q-method with weight 1/sigma_i^2, where
   * sigma_i is the centroid uncertainty estimated by detectStars (photon and
   * read noise, streak length, saturation floor). Faint or motion-blurred
   * stars therefore cannot dominate the solution.
   *
   * Outliers are typically detections blended with a nearby star that is not
   * in the ID catalog, whose centroid is pulled by ~0.5-1.5 px. With only ~5
   * matched stars a least-squares fit drags itself toward such a star, so
   * neither plain nor leave-one-out residuals reliably single it out (every
   * other LOO fit still contains it), and with 3 attitude degrees of
   * freedom the full fit can even absorb the outlier so that no residual
   * looks large. Instead, each star is removed in turn and the star whose
   * removal leaves the most self-consistent subset (lowest normalised RMS,
   * sqrt(mean((r_i/sigma_i)^2))) is the outlier candidate; it is rejected
   * if the attitude fitted to that subset predicts it further away than
   * max(rejectFloorPx, 4 sigma_i). Repeated while more than minInliers
   * stars remain.
   *
   * Final check: the RMS residual must not exceed
   * max(maxResidualPx, 3 * rms(sigma_i)).
   *
   * Identification needs minMatches (5) verified stars; once identity is
   * established the attitude may be computed from >= minInliers (4) of them.
   */
  function finalize(best, result, body, cat, cam, minMatches, maxResidualPx, opts = {}) {
    const fail = (reason, matches) => {
      result.reason = reason;
      result.matches = matches || [];
      return result;
    };
    if (!best) return fail('no catalog triangle matched');
    if (best.matches.length < minMatches) return fail(`only ${best.matches.length} stars verified`, best.matches);

    const minInliers = opts.minInliers ?? 4;
    const rejectFloorPx = opts.rejectFloorPx ?? 0.4;
    const sigmaInflation = opts.sigmaInflation ?? SIGMA_INFLATION;
    const pxScale = Math.atan(1 / cam.focalPx);
    const sig = body.sigmaPx || body.map(() => DEFAULT_SIGMA_PX);
    let matches = best.matches.slice();
    const rejected = [];

    const fitResiduals = (ms) => {
      const bv = ms.map((m) => body[m.det]);
      const rv = ms.map((m) => catVec(cat, m.cat));
      const sol = solveWahba(bv, rv, ms.map((m) => 1 / (sig[m.det] * sig[m.det])));
      return { sol, res: rv.map((r, n) => angleBetween(matVec(sol.A, r), bv[n])) };
    };
    const rmsOf = (arr) => Math.sqrt(arr.reduce((acc, e) => acc + e * e, 0) / arr.length);
    const normRms = (ms, res) => rmsOf(res.map((r, n) => r / (sig[ms[n].det] * pxScale)));

    while (matches.length > minInliers) {
      let bestIdx = -1, bestScore = Infinity, bestSol = null;
      for (let n = 0; n < matches.length; n++) {
        const subset = matches.filter((_, k) => k !== n);
        const sub = fitResiduals(subset);
        const score = normRms(subset, sub.res);
        if (score < bestScore) { bestScore = score; bestIdx = n; bestSol = sub.sol; }
      }
      const m = matches[bestIdx];
      const predictedOffset = angleBetween(matVec(bestSol.A, catVec(cat, m.cat)), body[m.det]);
      if (predictedOffset <= Math.max(rejectFloorPx, 4 * sig[m.det]) * pxScale) break;
      rejected.push({ ...m, predictedOffset });
      matches = matches.filter((_, n) => n !== bestIdx);
    }

    const { sol, res } = fitResiduals(matches);
    const rms = rmsOf(res);
    const sigRms = rmsOf(matches.map((m) => sig[m.det]));
    if (rms > Math.max(maxResidualPx, 3 * sigRms) * pxScale) {
      return fail(`fit residual ${(rms / pxScale).toFixed(2)} px too large`, matches);
    }

    matches.forEach((m, n) => { m.residual = res[n]; m.sigmaPx = sig[m.det]; });
    result.covariance = attitudeCovariance(
      matches.map((m) => matVec(sol.A, catVec(cat, m.cat))),
      matches.map((m) => sigmaInflation * sig[m.det] * pxScale)
    );
    result.ok = true;
    result.A = sol.A;
    result.q = sol.q;
    result.matches = matches;
    result.rejected = rejected;
    result.residualRms = rms;
    return result;
  }

  return {
    DEG,
    ARCSEC,
    dot,
    cross,
    normalize,
    matVec,
    matMul,
    transpose,
    angleBetween,
    radecToVec,
    vecToRadec,
    attitudeFromPointing,
    pointingFromAttitude,
    quatToMatrix,
    rotationMatrix,
    propagateAttitude,
    attitudeErrorAngle,
    attitudeErrorComponents,
    buildCatalog,
    makeCamera,
    pixelScaleArcsec,
    fovRadius,
    project,
    unproject,
    starsInView,
    makeRng,
    renderImage,
    detectStars,
    coneSearch,
    buildPairDatabase,
    pairsInRange,
    solveWahba,
    attitudeCovariance,
    SIGMA_INFLATION,
    estimateBackground,
    matchToPrediction,
    identify,
    track
  };
});
