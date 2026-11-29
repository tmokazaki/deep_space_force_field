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
