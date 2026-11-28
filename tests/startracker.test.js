// Star tracker pipeline verification (run with: npm test)
const test = require('node:test');
const assert = require('node:assert/strict');
const T = require('../js/startracker.js');
const DATA = require('../js/star_catalog.js');

const ARCSEC = T.ARCSEC;
const randomAttitude = (rng) => T.attitudeFromPointing(
  rng() * 360, Math.asin(2 * rng() - 1) / T.DEG, rng() * 360
);
const isOrthonormal = (A) => {
  const P = T.matMul(A, T.transpose(A));
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    if (Math.abs(P[i][j] - (i === j ? 1 : 0)) > 1e-12) return false;
  }
  return true;
};

test('catalog: known bright stars are at their ICRS positions', () => {
  const cat = T.buildCatalog(DATA);
  const find = (hip) => cat.hip.indexOf(hip);
  const sirius = find(32349);
  assert.ok(Math.abs(cat.ra[sirius] - 101.2872) < 1e-3 && Math.abs(cat.dec[sirius] + 16.7161) < 1e-3);
  assert.equal(DATA.NAMES[32349], 'Sirius');
  const polaris = find(11767);
  assert.ok(cat.dec[polaris] > 89.2);
  assert.ok(cat.count > 5000);
});

test('pointing <-> attitude round trip and orthonormality', () => {
  const rng = T.makeRng(3);
  for (let n = 0; n < 200; n++) {
    const ra = rng() * 360, dec = -89 + rng() * 178, roll = rng() * 360;
    const A = T.attitudeFromPointing(ra, dec, roll);
    assert.ok(isOrthonormal(A));
    const det = T.dot(T.cross(A[0], A[1]), A[2]);
    assert.ok(Math.abs(det - 1) < 1e-12, 'right-handed');
    const p = T.pointingFromAttitude(A);
    const wrap = (x) => ((x + 540) % 360) - 180;
    assert.ok(Math.abs(wrap(p.ra - ra)) < 1e-9 && Math.abs(p.dec - dec) < 1e-9 && Math.abs(wrap(p.roll - roll)) < 1e-9);
  }
});

test('roll = 0 puts celestial north up and east to the LEFT (real sky orientation)', () => {
  const cam = T.makeCamera({ fovDeg: 15 });
  const A = T.attitudeFromPointing(80, 10, 0);
  const north = T.project(cam, T.matVec(A, T.radecToVec(80, 12)));
  const east = T.project(cam, T.matVec(A, T.radecToVec(82, 10)));
  assert.ok(north.v < cam.cy && Math.abs(north.u - cam.cx) < 1e-6, 'north is up');
  assert.ok(east.u < cam.cx, 'east is left');
});

test('project / unproject are inverse', () => {
  const cam = T.makeCamera({ fovDeg: 20, width: 800 });
  const rng = T.makeRng(5);
  for (let n = 0; n < 100; n++) {
    const u = rng() * cam.width, v = rng() * cam.height;
    const p = T.project(cam, T.unproject(cam, u, v));
    assert.ok(Math.abs(p.u - u) < 1e-9 && Math.abs(p.v - v) < 1e-9);
  }
});

test('Davenport q-method recovers attitude exactly from noiseless vectors', () => {
  const rng = T.makeRng(11);
  for (let n = 0; n < 50; n++) {
    const A = randomAttitude(rng);
    const refs = [], bodies = [];
    for (let k = 0; k < 2 + (n % 6); k++) {
      const r = T.normalize([rng() - 0.5, rng() - 0.5, rng() - 0.5]);
      refs.push(r); bodies.push(T.matVec(A, r));
    }
    const sol = T.solveWahba(bodies, refs);
    assert.ok(T.attitudeErrorAngle(sol.A, A) < 1e-9, `n=${n}`);
    assert.ok(Math.abs(Math.hypot(...sol.q) - 1) < 1e-12);
  }
});

test('centroiding reaches sub-pixel accuracy on rendered stars', () => {
  const cat = T.buildCatalog(DATA);
  const cam = T.makeCamera({ fovDeg: 15 });
  const rng = T.makeRng(21);
  const errs = [];
  for (let n = 0; n < 10; n++) {
    const A = randomAttitude(rng);
    const { image, truthStars } = T.renderImage(cat, cam, A, rng);
    const det = T.detectStars(image, cam.width, cam.height);
    for (const d of det.stars.slice(0, 5)) {
      let best = Infinity;
      for (const s of truthStars) best = Math.min(best, Math.hypot(s.u - d.u, s.v - d.v));
      errs.push(best);
    }
  }
  errs.sort((a, b) => a - b);
  const median = errs[errs.length >> 1];
  assert.ok(median < 0.1, `median centroid error ${median} px`);
});

test('hot pixels are rejected by the blob size filter', () => {
  const cat = T.buildCatalog(DATA);
  const cam = T.makeCamera({ fovDeg: 15, hotPixels: 200 });
  const rng = T.makeRng(8);
  const A = randomAttitude(rng);
  const { image, truthStars } = T.renderImage(cat, cam, A, rng);
  const det = T.detectStars(image, cam.width, cam.height);
  for (const d of det.stars) {
    const nearest = Math.min(...truthStars.map((s) => Math.hypot(s.u - d.u, s.v - d.v)));
    assert.ok(nearest < 2, `spurious detection at (${d.u}, ${d.v})`);
  }
});

test('lost-in-space: identifies and solves random attitudes with arcsecond accuracy', () => {
  const full = T.buildCatalog(DATA, 6.0);
  const idCat = T.buildCatalog(DATA, 5.5);
  const cam = T.makeCamera({ fovDeg: 15, hotPixels: 30 });
  const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(cam));
  const rng = T.makeRng(42);
  const N = 40;
  let solved = 0;
  let worst = 0;
  for (let n = 0; n < N; n++) {
    const A = randomAttitude(rng);
    const { image } = T.renderImage(full, cam, A, rng);
    const det = T.detectStars(image, cam.width, cam.height);
    const r = T.identify(det.stars, cam, idCat, db);
    if (!r.ok) continue;
    const err = T.attitudeErrorComponents(r.A, A);
    // A wrong identification would give an error of degrees, never arcsec.
    assert.ok(err.total < 60 * ARCSEC, `attempt ${n}: error ${err.total / ARCSEC}"`);
    worst = Math.max(worst, err.crossBoresight);
    solved++;
    // Every verified match must point at the catalog star actually imaged.
    for (const m of r.matches) {
      const pred = T.project(cam, T.matVec(A, [idCat.vec[m.cat * 3], idCat.vec[m.cat * 3 + 1], idCat.vec[m.cat * 3 + 2]]));
      assert.ok(Math.hypot(pred.u - det.stars[m.det].u, pred.v - det.stars[m.det].v) < 1.0);
    }
  }
  assert.ok(solved >= 0.95 * N, `solved ${solved}/${N}`);
  assert.ok(worst < 10 * ARCSEC, `worst cross-boresight error ${worst / ARCSEC}"`);
});

test('mirror-image star field is not falsely identified', () => {
  const idCat = T.buildCatalog(DATA, 5.5);
  const cam = T.makeCamera({ fovDeg: 15 });
  const db = T.buildPairDatabase(idCat, 2 * T.fovRadius(cam));
  const rng = T.makeRng(99);
  let falseSolutions = 0;
  for (let n = 0; n < 20; n++) {
    const A = randomAttitude(rng);
    const stars = T.starsInView(idCat, cam, A)
      .sort((a, b) => a.mag - b.mag).slice(0, 15)
      .map((s) => ({ u: cam.width - s.u, v: s.v })); // left-right mirror
    const r = T.identify(stars, cam, idCat, db);
    if (r.ok) falseSolutions++;
  }
  assert.equal(falseSolutions, 0);
});
