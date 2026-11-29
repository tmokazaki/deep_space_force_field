#!/usr/bin/env node
/*
 * Star tracker accuracy / robustness benchmark.
 *
 * Runs seeded Monte Carlo campaigns (random attitudes uniformly distributed
 * on SO(3)) for a baseline configuration and one-at-a-time parameter sweeps,
 * and prints Markdown tables. All numbers quoted in
 * docs/star_tracker_simulation_specification.md come from this script.
 *
 * Usage: node tools/benchmark_star_tracker.js [trials=100] [seed=12345]
 */
const T = require('../js/startracker.js');
const DATA = require('../js/star_catalog.js');

const N = parseInt(process.argv[2] || '100', 10);
const ONLY = process.argv[4]; // optional: 'static' | 'rate' | 'cov' (run one section only)
const SEED = parseInt(process.argv[3] || '12345', 10);
const FALSE_LIMIT = 60 * T.ARCSEC; // a solution worse than 60" counts as false/degraded

const imageCatalog = T.buildCatalog(DATA, 6.0);
const mean = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : NaN);
const pct = (a, p) => {
  if (!a.length) return NaN;
  const s = a.slice().sort((x, y) => x - y);
  return s[Math.min(s.length - 1, Math.floor(p * s.length))];
};
const ms = (t0) => Number(process.hrtime.bigint() - t0) / 1e6;

function campaign(camOpts, idMag) {
  const cam = T.makeCamera(camOpts);
  const idCat = T.buildCatalog(DATA, idMag);
  let t0 = process.hrtime.bigint();
  const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(cam));
  const dbMs = ms(t0);
  const rng = T.makeRng(SEED);
  const r = { solved: 0, lost: 0, bad: 0, xb: [], roll: [], det: [], ids: [], res: [], tR: [], tD: [], tI: [] };
  for (let n = 0; n < N; n++) {
    const A = T.attitudeFromPointing(rng() * 360, Math.asin(2 * rng() - 1) / T.DEG, rng() * 360);
    t0 = process.hrtime.bigint();
    const { image } = T.renderImage(imageCatalog, cam, A, rng);
    r.tR.push(ms(t0));
    t0 = process.hrtime.bigint();
    const det = T.detectStars(image, cam.width, cam.height);
    r.tD.push(ms(t0));
    t0 = process.hrtime.bigint();
    const sol = T.identify(det.stars, cam, idCat, db);
    r.tI.push(ms(t0));
    r.det.push(det.stars.length);
    if (!sol.ok) { r.lost++; continue; }
    const e = T.attitudeErrorComponents(sol.A, A);
    if (e.total > FALSE_LIMIT) { r.bad++; continue; }
    r.solved++;
    r.xb.push(e.crossBoresight / T.ARCSEC);
    r.roll.push(e.roll / T.ARCSEC);
    r.ids.push(sol.matches.length);
    r.res.push(sol.residualRms / T.ARCSEC);
  }
  return { cam, idCat, db, dbMs, ...r };
}

const f = (x, d = 2) => (Number.isFinite(x) ? x.toFixed(d) : '–');
const header = '| Case | Solved | Lost | False (>60″) | Cross-boresight mean / p95 [″] | Roll mean / p95 [″] | Detected / identified | Fit rms [″] |\n| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |';
const row = (name, r) =>
  `| ${name} | ${r.solved} | ${r.lost} | ${r.bad} | ${f(mean(r.xb))} / ${f(pct(r.xb, 0.95))} | ${f(mean(r.roll))} / ${f(pct(r.roll, 0.95))} | ${f(mean(r.det), 1)} / ${f(mean(r.ids), 1)} | ${f(mean(r.res))} |`;

const base = { fovDeg: 15, hotPixels: 30 };
const sweeps = [
  ['Baseline (15°, 100 ms, RN 10 e⁻, 30 hot px, V ≤ 5.5)', base, 5.5],
  ['FOV 8°', { ...base, fovDeg: 8 }, 5.5],
  ['FOV 10°', { ...base, fovDeg: 10 }, 5.5],
  ['FOV 20°', { ...base, fovDeg: 20 }, 5.5],
  ['FOV 25°', { ...base, fovDeg: 25 }, 5.5],
  ['ID catalog V ≤ 4.5', base, 4.5],
  ['ID catalog V ≤ 5.0', base, 5.0],
  ['ID catalog V ≤ 6.0', base, 6.0],
  ['Exposure 20 ms', { ...base, exposure: 0.02 }, 5.5],
  ['Exposure 50 ms', { ...base, exposure: 0.05 }, 5.5],
  ['Exposure 400 ms', { ...base, exposure: 0.4 }, 5.5],
  ['Read noise 30 e⁻', { ...base, readNoise: 30 }, 5.5],
  ['Read noise 60 e⁻', { ...base, readNoise: 60 }, 5.5],
  ['Hot pixels 0', { ...base, hotPixels: 0 }, 5.5],
  ['Hot pixels 300', { ...base, hotPixels: 300 }, 5.5]
];

if (!ONLY || ONLY === 'static') {
console.log(`## Accuracy (${N} random attitudes per case, seed ${SEED})\n`);
console.log(header);
const timing = [];
for (const [name, opts, mag] of sweeps) {
  const r = campaign(opts, mag);
  console.log(row(name, r));
  timing.push([name, r]);
}

console.log('\n## Timing (Node.js, single thread)\n');
console.log('| Case | ID stars | Pairs | DB build [ms] | Render [ms] | Detect [ms] | Identify mean / max [ms] |\n| :--- | ---: | ---: | ---: | ---: | ---: | ---: |');
for (const [name, r] of timing) {
  console.log(`| ${name} | ${r.idCat.count} | ${r.db.count} | ${f(r.dbMs, 0)} | ${f(mean(r.tR), 1)} | ${f(mean(r.tD), 1)} | ${f(mean(r.tI))} / ${f(Math.max(...r.tI), 1)} |`);
}

// Centroid accuracy and completeness versus magnitude (baseline sensor).
const cam = T.makeCamera(base);
const rng = T.makeRng(SEED + 1);
const bins = new Map();
for (let n = 0; n < 2 * N; n++) {
  const A = T.attitudeFromPointing(rng() * 360, Math.asin(2 * rng() - 1) / T.DEG, rng() * 360);
  const { image, truthStars } = T.renderImage(imageCatalog, cam, A, rng);
  const det = T.detectStars(image, cam.width, cam.height, { maxStars: 1000 });
  for (const s of truthStars) {
    if (s.u < 6 || s.v < 6 || s.u > cam.width - 6 || s.v > cam.height - 6) continue;
    const key = Math.min(5.5, Math.max(0, Math.floor(s.mag * 2) / 2));
    if (!bins.has(key)) bins.set(key, { n: 0, found: 0, err: [] });
    const b = bins.get(key);
    b.n++;
    let best = Infinity;
    for (const d of det.stars) best = Math.min(best, Math.hypot(d.u - s.u, d.v - s.v));
    if (best < 1.5) { b.found++; b.err.push(best); }
  }
}
console.log('\n## Centroid accuracy vs magnitude (baseline sensor)\n');
console.log('| V | Stars | Detected | Median error [px] | p95 error [px] | Signal [e⁻] | Peak pixel [e⁻] |\n| :--- | ---: | ---: | ---: | ---: | ---: | ---: |');
for (const key of [...bins.keys()].sort((a, b) => a - b)) {
  const b = bins.get(key);
  const m = key + 0.25;
  const flux = cam.zeroPointFlux * Math.pow(10, -0.4 * m) * cam.exposure;
  const peak = Math.min(cam.fullWell, flux / (2 * Math.PI * cam.psfSigma ** 2));
  const label = key >= 5.5 ? '5.5–6.0' : `${key.toFixed(1)}–${(key + 0.5).toFixed(1)}`;
  console.log(`| ${label} | ${b.n} | ${f(100 * b.found / b.n, 1)} % | ${f(pct(b.err, 0.5), 3)} | ${f(pct(b.err, 0.95), 3)} | ${f(flux, 0)} | ${f(peak, 0)}${peak >= cam.fullWell ? ' (sat.)' : ''} |`);
}
}

// ---------------------------------------------------------------------------
// Angular-rate sweep: lost-in-space vs tracking (ROI) under motion blur.
// Tracking prediction = attitude 0.5 s earlier propagated with a gyro rate
// that has a uniform +-0.01 deg/s error per axis.
// ---------------------------------------------------------------------------
if (!ONLY || ONLY === 'rate') {
  const camR = T.makeCamera(base);
  const idCat = T.buildCatalog(DATA, 5.5);
  const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(camR));
  const GROSS = 0.1 * T.DEG;
  const rows = [];
  const cases = [0, 1, 2, 3, 4, 6, 8, 10].map((r) => [`${r}°/s cross-boresight`, [0, r, 0]])
    .concat([['20°/s roll', [0, 0, 20]]]);
  for (const [name, axisDeg] of cases) {
    const omega = axisDeg.map((x) => x * T.DEG);
    const rng = T.makeRng(SEED + 7);
    const L = { ok: 0, gross: 0, xb: [], roll: [], z: [] };
    const K = { ok: 0, gross: 0, xb: [], roll: [], z: [] };
    let streak = 0;
    for (let n = 0; n < N; n++) {
      const A = T.attitudeFromPointing(rng() * 360, Math.asin(2 * rng() - 1) / T.DEG, rng() * 360);
      const { image, truthStars } = T.renderImage(imageCatalog, camR, A, rng, { omega });
      streak += truthStars.length ? truthStars.reduce((a, s) => a + s.streakPx, 0) / truthStars.length : 0;
      const gyro = omega.map((w) => w + 0.01 * T.DEG * (2 * rng() - 1));
      const pred = T.propagateAttitude(T.propagateAttitude(A, omega, -0.5), gyro, 0.5);
      const det = T.detectStars(image, camR.width, camR.height);
      for (const [acc, r] of [[L, T.identify(det.stars, camR, idCat, db)], [K, T.track(image, camR, idCat, pred, { omega: gyro })]]) {
        if (!r.ok) continue;
        const e = T.attitudeErrorComponents(r.A, A);
        if (e.total > GROSS) { acc.gross++; continue; }
        acc.ok++;
        acc.xb.push(e.crossBoresight / T.ARCSEC);
        acc.roll.push(e.roll / T.ARCSEC);
        acc.z.push(e.roll / r.covariance.sigmaRoll);
      }
    }
    rows.push([name, streak / N, L, K]);
  }
  console.log(`\n## Angular rate sweep (${N} attitudes per rate; 100 ms exposure; tracking prediction from 0.5 s with ±0.01°/s gyro error)\n`);
  console.log('| Rate | Mean streak [px] | LIS solved | LIS gross (>0.1°) | LIS cross-bs / roll mean [″] | Track solved | Track gross | Track cross-bs / roll mean [″] | Roll err/σ median (LIS / track) |');
  console.log('| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |');
  for (const [name, st, L, K] of rows) {
    console.log(`| ${name} | ${f(st, 1)} | ${L.ok} | ${L.gross} | ${f(mean(L.xb))} / ${f(mean(L.roll))} | ${K.ok} | ${K.gross} | ${f(mean(K.xb))} / ${f(mean(K.roll))} | ${f(pct(L.z, 0.5))} / ${f(pct(K.z, 0.5))} |`);
  }
}

// ---------------------------------------------------------------------------
// Covariance consistency: actual error divided by the reported 1-sigma.
// Calibrated Gaussian: |roll|/sigma is half-normal (median 0.67, p95 1.96);
// cross-boresight/sigma (2-D) has median 0.83, p95 1.73.
// ---------------------------------------------------------------------------
if (!ONLY || ONLY === 'cov') {
  const camC = T.makeCamera(base);
  const idCat = T.buildCatalog(DATA, 5.5);
  const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(camC));
  console.log(`\n## Covariance consistency (${N} attitudes per case; error / reported 1σ)\n`);
  console.log('| Solver | Rate | Solved | Cross-bs/σ median / p95 / >3σ | Roll/σ median / p95 / >3σ |');
  console.log('| :--- | :--- | ---: | ---: | ---: |');
  const frac = (a) => `${f(100 * a.filter((z) => z > 3).length / Math.max(1, a.length), 0)} %`;
  for (const [solver, rate] of [['Lost-in-space', 0], ['Lost-in-space', 3], ['Tracking', 0], ['Tracking', 3], ['Tracking', 8]]) {
    const rng = T.makeRng(SEED + 900 + rate);
    const zx = [], zr = [];
    const omega = [0, rate * T.DEG, 0];
    for (let n = 0; n < N; n++) {
      const A = T.attitudeFromPointing(rng() * 360, Math.asin(2 * rng() - 1) / T.DEG, rng() * 360);
      const { image } = T.renderImage(imageCatalog, camC, A, rng, { omega });
      let r;
      if (solver === 'Tracking') {
        const gyro = omega.map((w) => w + 0.01 * T.DEG * (2 * rng() - 1));
        r = T.track(image, camC, idCat, T.propagateAttitude(T.propagateAttitude(A, omega, -0.5), gyro, 0.5), { omega: gyro });
      } else {
        r = T.identify(T.detectStars(image, camC.width, camC.height).stars, camC, idCat, db);
      }
      if (!r.ok) continue;
      const e = T.attitudeErrorComponents(r.A, A);
      zx.push(e.crossBoresight / r.covariance.sigmaCrossBoresight);
      zr.push(e.roll / r.covariance.sigmaRoll);
    }
    console.log(`| ${solver} | ${rate}°/s | ${zx.length} | ${f(pct(zx, 0.5))} / ${f(pct(zx, 0.95))} / ${frac(zx)} | ${f(pct(zr, 0.5))} / ${f(pct(zr, 0.95))} / ${frac(zr)} |`);
  }
}
