// Numerical verification suite for the CRTBP core (docs: VER-01 .. VER-07).
// Run with: node --test   (or: npm test)
const test = require('node:test');
const assert = require('node:assert/strict');
const C = require('../js/crtbp.js');

const MU_EM = 0.01215;
const close = (actual, expected, tol, msg) =>
  assert.ok(Math.abs(actual - expected) < tol, `${msg}: ${actual} vs ${expected} (tol ${tol})`);

test('VER-01..03: Earth-Moon collinear points match Szebehely (1967)', () => {
  const c = C.collinearPoints(MU_EM);
  close(c.L1, 0.8369180073, 1e-9, 'L1');
  close(c.L2, 1.1556799131, 1e-9, 'L2');
  close(c.L3, -1.0050624018, 1e-9, 'L3');
});

test('VER-04/05: triangular points are equilateral with both primaries', () => {
  for (const mu of [0.0001, MU_EM, 0.1, 0.5]) {
    const L = C.lagrangePoints(mu);
    for (const key of ['L4', 'L5']) {
      const p = L[key];
      close(Math.hypot(p.x + mu, p.y), 1, 1e-14, `${key} r1 (mu=${mu})`);
      close(Math.hypot(p.x - 1 + mu, p.y), 1, 1e-14, `${key} r2 (mu=${mu})`);
    }
    assert.equal(L.L4.y, -L.L5.y);
  }
});

test('VER-06: equal binary (mu = 0.5) symmetry', () => {
  const c = C.collinearPoints(0.5);
  close(c.L1, 0, 1e-12, 'L1');
  close(c.L2, -c.L3, 1e-12, 'L2 = -L3');
  close(c.L2, 1.1984061446, 1e-9, 'L2');
});

test('VER-07: |grad Omega| vanishes at all Lagrange points (exact field)', () => {
  for (const mu of [0.0001, 0.0012, MU_EM, 0.1, 0.3, 0.5]) {
    const L = C.lagrangePoints(mu);
    for (const [key, p] of Object.entries(L)) {
      const g = C.gradient(p.x, p.y, 0, mu);
      assert.ok(Math.hypot(g.fx, g.fy, g.fz) < 1e-9, `${key} mu=${mu}: |grad| = ${Math.hypot(g.fx, g.fy)}`);
    }
  }
});

test('CRT-01: collinear points are ordered L3 < M1 < L1 < M2 < L2', () => {
  for (const mu of [0.0001, MU_EM, 0.1, 0.3, 0.49]) {
    const c = C.collinearPoints(mu);
    assert.ok(c.L3 < -mu && -mu < c.L1 && c.L1 < 1 - mu && 1 - mu < c.L2, `mu=${mu}: ${JSON.stringify(c)}`);
  }
});

test('CRT-02: gradient matches a central finite difference of the potential', () => {
  const h = 1e-6;
  for (const eps of [0, C.VISUAL_SOFTENING]) {
    for (const [x, y, z] of [[0.3, 0.4, 0.1], [-0.7, -0.2, 0.05], [1.3, 0.6, -0.2]]) {
      const g = C.gradient(x, y, z, MU_EM, eps);
      const P = (a, b, c) => C.potential(a, b, c, MU_EM, eps);
      close(g.fx, (P(x + h, y, z) - P(x - h, y, z)) / (2 * h), 1e-6, `fx eps=${eps}`);
      close(g.fy, (P(x, y + h, z) - P(x, y - h, z)) / (2 * h), 1e-6, `fy eps=${eps}`);
      close(g.fz, (P(x, y, z + h) - P(x, y, z - h)) / (2 * h), 1e-6, `fz eps=${eps}`);
    }
  }
});

test('INT-01: integrator: particle placed at L4 stays at rest', () => {
  const p = C.lagrangePoints(MU_EM).L4;
  const s = { x: p.x, y: p.y, vx: 0, vy: 0 };
  for (let i = 0; i < 10000; i++) C.stepPlanar(s, 0.005, MU_EM);
  assert.ok(Math.hypot(s.x - p.x, s.y - p.y) < 1e-9, `drifted to (${s.x}, ${s.y})`);
});

test('INT-02: integrator: Jacobi constant conserved on a Trojan libration orbit', () => {
  const p = C.lagrangePoints(MU_EM).L4;
  const s = { x: p.x + 0.005, y: p.y, vx: 0, vy: 0 };
  const c0 = C.jacobi(s.x, s.y, 0, s.vx, s.vy, 0, MU_EM);
  let maxErr = 0;
  for (let i = 0; i < 20000; i++) {
    C.stepPlanar(s, 0.01, MU_EM);
    maxErr = Math.max(maxErr, Math.abs(C.jacobi(s.x, s.y, 0, s.vx, s.vy, 0, MU_EM) - c0));
  }
  assert.ok(maxErr < 1e-6, `max |dC| = ${maxErr}`);
});

test('INT-03: integrator: second-order convergence', () => {
  // Smooth Trojan orbit well away from both primaries (no close encounters).
  const p = C.lagrangePoints(MU_EM).L4;
  const run = (dt) => {
    const s = { x: p.x + 0.05, y: p.y, vx: 0.02, vy: 0.03 };
    for (let i = 0; i < Math.round(5 / dt); i++) C.stepPlanar(s, dt, MU_EM);
    return s;
  };
  const ref = run(1e-5);
  const err = (dt) => { const s = run(dt); return Math.hypot(s.x - ref.x, s.y - ref.y, s.vx - ref.vx, s.vy - ref.vy); };
  const ratio = err(0.02) / err(0.01);
  assert.ok(ratio > 3.5 && ratio < 4.5, `error ratio ${ratio} (expected ~4)`);
});
