/* =========================================================================
   CRTBP PHYSICS CORE (pure functions, no DOM / Three.js dependency)

   Circular Restricted Three-Body Problem in the non-dimensional synodic
   (rotating) frame: M1 = 1 - mu at (-mu, 0, 0), M2 = mu at (1 - mu, 0, 0).

   Loaded as a classic <script> in the browser (exposes window.CRTBP) so the
   suite still works from file://, and via require() in Node for tests.
   ========================================================================= */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) {
    module.exports = api;
  } else {
    root.CRTBP = api;
  }
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  /**
   * Softening length used ONLY for the visual potential surface, so the
   * mesh does not spike to infinity at the primaries. Dynamics and the
   * Lagrange point solver use the exact (eps = 0) field.
   */
  const VISUAL_SOFTENING = 0.035;

  /** Effective potential Omega(x, y, z). eps > 0 softens the singularities. */
  function potential(x, y, z, mu, eps = 0) {
    const e2 = eps * eps;
    const r1 = Math.sqrt((x + mu) * (x + mu) + y * y + z * z + e2);
    const r2 = Math.sqrt((x - 1 + mu) * (x - 1 + mu) + y * y + z * z + e2);
    return 0.5 * (x * x + y * y) + (1 - mu) / r1 + mu / r2;
  }

  /** Gradient of Omega: net gravitational + centrifugal acceleration. */
  function gradient(x, y, z, mu, eps = 0) {
    const e2 = eps * eps;
    const dx1 = x + mu;
    const dx2 = x - 1 + mu;
    const r1sq = dx1 * dx1 + y * y + z * z + e2;
    const r2sq = dx2 * dx2 + y * y + z * z + e2;
    const k1 = (1 - mu) / (r1sq * Math.sqrt(r1sq));
    const k2 = mu / (r2sq * Math.sqrt(r2sq));
    return {
      fx: x - k1 * dx1 - k2 * dx2,
      fy: y - k1 * y - k2 * y,
      fz: -k1 * z - k2 * z
    };
  }

  /** Collinear points L1, L2, L3 via Newton-Raphson on dOmega/dx (y = z = 0). */
  function collinearPoints(mu) {
    const f = (x) => {
      const d1 = x + mu;
      const d2 = x - (1 - mu);
      return x - (1 - mu) * Math.sign(d1) / (d1 * d1) - mu * Math.sign(d2) / (d2 * d2);
    };
    const df = (x) => {
      const d1 = Math.abs(x + mu);
      const d2 = Math.abs(x - (1 - mu));
      return 1 + 2 * (1 - mu) / (d1 * d1 * d1) + 2 * mu / (d2 * d2 * d2);
    };
    const newton = (guess) => {
      let x = guess;
      for (let i = 0; i < 50; i++) {
        const dx = f(x) / df(x);
        x -= dx;
        if (Math.abs(dx) < 1e-14) break;
      }
      return x;
    };

    const gamma = Math.cbrt(mu / 3);
    return {
      L1: newton(1 - mu - gamma),
      L2: newton(1 - mu + gamma),
      L3: newton(-1 - (5 / 12) * mu)
    };
  }

  /** All five Lagrange points as {x, y} in the synodic frame. */
  function lagrangePoints(mu) {
    const c = collinearPoints(mu);
    const xt = 0.5 - mu;
    const yt = Math.sqrt(3) / 2;
    return {
      L1: { x: c.L1, y: 0 },
      L2: { x: c.L2, y: 0 },
      L3: { x: c.L3, y: 0 },
      L4: { x: xt, y: yt },
      L5: { x: xt, y: -yt }
    };
  }

  /** Jacobi constant C = 2*Omega - v^2 (exact field). */
  function jacobi(x, y, z, vx, vy, vz, mu) {
    return 2 * potential(x, y, z, mu) - (vx * vx + vy * vy + vz * vz);
  }

  /**
   * One planar step of the synodic equations of motion
   *   x'' - 2y' = dOmega/dx,  y'' + 2x' = dOmega/dy
   *
   * Symmetric (Strang) splitting, 2nd order:
   *   half kick by grad(Omega) -> half Coriolis rotation -> drift
   *   -> half Coriolis rotation -> half kick.
   * The Coriolis term v' = 2(vy, -vx) is a pure rotation of the velocity by
   * angle -2t, applied exactly (cos/sin), so it does no work; combined with
   * the symmetric kicks this keeps the Jacobi constant bounded instead of
   * drifting secularly as explicit Euler does.
   *
   * state = {x, y, vx, vy}; mutated in place and returned.
   */
  function stepPlanar(state, dt, mu) {
    const c = Math.cos(-dt); // half rotation: angle (-2 * dt) / 2
    const s = Math.sin(-dt);
    let { x, y, vx, vy } = state;

    let g = gradient(x, y, 0, mu);
    vx += 0.5 * dt * g.fx;
    vy += 0.5 * dt * g.fy;

    let rx = vx * c - vy * s;
    vy = vx * s + vy * c;
    vx = rx;

    x += dt * vx;
    y += dt * vy;

    rx = vx * c - vy * s;
    vy = vx * s + vy * c;
    vx = rx;

    g = gradient(x, y, 0, mu);
    vx += 0.5 * dt * g.fx;
    vy += 0.5 * dt * g.fy;

    state.x = x; state.y = y; state.vx = vx; state.vy = vy;
    return state;
  }

  return {
    VISUAL_SOFTENING,
    potential,
    gradient,
    collinearPoints,
    lagrangePoints,
    jacobi,
    stepPlanar
  };
});
