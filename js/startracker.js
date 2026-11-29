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
   */
  function renderImage(cat, cam, A, rng = makeRng(1)) {
    const W = cam.width, H = cam.height;
    const img = new Float32Array(W * H);
    const sig = cam.psfSigma;
    const rad = Math.ceil(sig * 4);
    const k = 1 / (Math.SQRT2 * sig);
    const stars = starsInView(cat, cam, A, rad);

    const ex = new Float64Array(2 * rad + 2);
    const ey = new Float64Array(2 * rad + 2);
    for (const s of stars) {
      const flux = cam.zeroPointFlux * Math.pow(10, -0.4 * s.mag) * cam.exposure;
      const i0 = Math.floor(s.u) - rad;
      const j0 = Math.floor(s.v) - rad;
      const n = 2 * rad + 1;
      for (let t = 0; t <= n; t++) {
        ex[t] = erf((i0 + t - s.u) * k);
        ey[t] = erf((j0 + t - s.v) * k);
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
  function detectStars(input, W, H, opts = {}) {
    // Work on a copy so the caller's frame (e.g. for display) is untouched.
    let img = opts.inPlace ? input : Float32Array.from(input);
    const kSigma = opts.kSigma ?? 5;
    const minPixels = opts.minPixels ?? 3;
    const maxStars = opts.maxStars ?? 30;
    const win = opts.window ?? 3;
    const edgeMargin = opts.edgeMargin ?? win + 1;

    const sample = [];
    const stepS = Math.max(1, Math.floor(img.length / 20000));
    for (let p = 0; p < img.length; p += stepS) sample.push(img[p]);
    sample.sort((a, b) => a - b);
    const median = sample[sample.length >> 1];
    const dev = sample.map((v) => Math.abs(v - median)).sort((a, b) => a - b);
    const sigma = Math.max(1e-6, 1.4826 * dev[dev.length >> 1]);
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
      stack[sp++] = p;
      visited[p] = 1;
      while (sp > 0) {
        const q = stack[--sp];
        count++;
        flux += img[q] - median;
        if (img[q] > img[peak]) peak = q;
        const qx = q % W, qy = (q - qx) / W;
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
      blobs.push({ peak, flux, pixels: count });
    }

    blobs.sort((a, b) => b.flux - a.flux);
    const out = [];
    for (const b of blobs.slice(0, maxStars)) {
      const px = b.peak % W, py = (b.peak - px) / W;
      // Spots whose centroid window is cut by the detector edge have a
      // truncated PSF and a biased centroid (pulled inward by up to ~0.5 px),
      // so they are not used, as on real trackers.
      if (px < edgeMargin || py < edgeMargin || px >= W - edgeMargin || py >= H - edgeMargin) continue;
      let sw = 0, su = 0, sv = 0;
      for (let y = Math.max(0, py - win); y <= Math.min(H - 1, py + win); y++) {
        for (let x = Math.max(0, px - win); x <= Math.min(W - 1, px + win); x++) {
          const w = img[y * W + x] - median;
          if (w <= 0) continue;
          sw += w; su += w * (x + 0.5); sv += w * (y + 0.5);
        }
      }
      if (sw <= 0) continue;
      out.push({ u: su / sw, v: sv / sw, flux: b.flux, pixels: b.pixels });
    }
    return { stars: out, background: median, noise: sigma, threshold: thr, hotPixelsRemoved: cleaned };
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
    const fovR = fovRadius(cam) + 0.01;

    const verify = (A) => {
      // Project catalog stars inside the FOV and pair with detections.
      const matches = [];
      const used = new Set();
      const cand = [];
      for (const c of coneSearch(cat, A[2], fovR)) {
        const r = catVec(cat, c);
        const p = project(cam, matVec(A, r));
        if (!p || p.u < -2 || p.v < -2 || p.u > cam.width + 2 || p.v > cam.height + 2) continue;
        cand.push({ c, u: p.u, v: p.v });
      }
      for (let d = 0; d < detections.length; d++) {
        let bestC = -1, bestD = matchRadiusPx;
        for (const p of cand) {
          const dist = Math.hypot(p.u - detections[d].u, p.v - detections[d].v);
          if (dist < bestD && !used.has(p.c)) { bestD = dist; bestC = p.c; }
        }
        if (bestC >= 0) { used.add(bestC); matches.push({ det: d, cat: bestC, residualPx: bestD }); }
      }
      return matches;
    };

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
   * Refines the best hypothesis with all verified stars and checks that the
   * final fit is consistent with centroiding noise.
   *
   * Outliers are typically detections blended with a nearby star that is not
   * in the ID catalog, whose centroid is pulled by ~0.5-1.5 px. With only ~5
   * matched stars a least-squares fit drags itself toward such a star, so
   * neither plain nor leave-one-out residuals reliably single it out (every
   * other LOO fit still contains it), and with 3 attitude degrees of
   * freedom the full fit can even absorb the outlier so that no residual
   * looks large. Instead, each star is removed in turn and the star whose
   * removal leaves the most self-consistent subset (lowest RMS of the
   * remaining stars' residuals) is the outlier candidate; it is rejected if
   * the attitude fitted to that subset predicts it more than rejectFloorPx
   * (0.4 px) away. Repeated while more than minInliers stars remain.
   * Genuine centroid errors are ~0.02 px (median) and rarely exceed 0.2 px,
   * so a clean subset stands out clearly.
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
    const pxScale = Math.atan(1 / cam.focalPx);
    let matches = best.matches.slice();
    const rejected = [];

    const fitResiduals = (ms) => {
      const bv = ms.map((m) => body[m.det]);
      const rv = ms.map((m) => catVec(cat, m.cat));
      const sol = solveWahba(bv, rv);
      return { sol, res: rv.map((r, n) => angleBetween(matVec(sol.A, r), bv[n])) };
    };
    const rmsOf = (arr) => Math.sqrt(arr.reduce((acc, e) => acc + e * e, 0) / arr.length);

    while (matches.length > minInliers) {
      let bestIdx = -1, bestRms = Infinity, bestSol = null;
      for (let n = 0; n < matches.length; n++) {
        const sub = fitResiduals(matches.filter((_, k) => k !== n));
        const r = rmsOf(sub.res);
        if (r < bestRms) { bestRms = r; bestIdx = n; bestSol = sub.sol; }
      }
      const m = matches[bestIdx];
      const predictedOffset = angleBetween(matVec(bestSol.A, catVec(cat, m.cat)), body[m.det]);
      if (predictedOffset <= rejectFloorPx * pxScale) break;
      rejected.push({ ...m, predictedOffset });
      matches = matches.filter((_, n) => n !== bestIdx);
    }

    const { sol, res } = fitResiduals(matches);
    const rms = rmsOf(res);
    if (rms > maxResidualPx * pxScale) return fail(`fit residual ${(rms / pxScale).toFixed(2)} px too large`, matches);

    matches.forEach((m, n) => { m.residual = res[n]; });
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
    identify
  };
});
