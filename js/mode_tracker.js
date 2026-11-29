/* =========================================================================
   MODE 3: STAR TRACKER SIMULATION (scene, sensor display, controls)

   Uses the globals created by the main script in index.html (THREE, scene,
   camera, controls, playHumSound) and the pure modules StarTracker and
   STAR_CATALOG. All algorithmic work lives in js/startracker.js.
   ========================================================================= */
(function () {
  'use strict';

  const T = window.StarTracker;
  const DEG = T.DEG;
  const ARCSEC = T.ARCSEC;
  const SKY_RADIUS = 18;

  // Inertial (ICRS, z = celestial north) -> scene (y-up for OrbitControls).
  const toScene = (v) => new THREE.Vector3(v[0], v[2], -v[1]);

  /* ---------------------------------------------------------------------
     State
     --------------------------------------------------------------------- */
  const state = {
    ra: 83.8, dec: -1.0, roll: 0,
    fov: 15, exposureMs: 100, readNoise: 10, hotPixels: 30, idMag: 5.5,
    auto: false, autoTimer: 0, mcRunning: false
  };

  const fullCatalog = T.buildCatalog(STAR_CATALOG, 6.0);
  let idCatalog = null;
  let pairDb = null;
  let dbKey = '';
  let lastResult = null;
  const rng = T.makeRng((Date.now() & 0xffffffff) >>> 0);

  const makeCam = () => T.makeCamera({
    width: 1024,
    fovDeg: state.fov,
    exposure: state.exposureMs / 1000,
    readNoise: state.readNoise,
    hotPixels: state.hotPixels
  });

  /** (Re)builds the identification catalog and pair database when needed. */
  function ensureDatabase(cam) {
    const key = `${state.fov}|${state.idMag}`;
    if (key === dbKey) return 0;
    const t0 = performance.now();
    idCatalog = T.buildCatalog(STAR_CATALOG, state.idMag);
    pairDb = T.buildPairDatabase(idCatalog, 2 * T.fovRadius(cam));
    dbKey = key;
    return performance.now() - t0;
  }

  /* ---------------------------------------------------------------------
     3D scene: celestial sphere, spacecraft rig and tracker FOV pyramid
     --------------------------------------------------------------------- */
  const group = new THREE.Group();
  group.visible = false;
  scene.add(group);

  function makeDiscTexture(ring) {
    const c = document.createElement('canvas');
    c.width = c.height = 64;
    const g = c.getContext('2d');
    if (ring) {
      g.strokeStyle = '#fff';
      g.lineWidth = 6;
      g.beginPath(); g.arc(32, 32, 24, 0, Math.PI * 2); g.stroke();
    } else {
      const grd = g.createRadialGradient(32, 32, 0, 32, 32, 32);
      grd.addColorStop(0, 'rgba(255,255,255,1)');
      grd.addColorStop(0.35, 'rgba(255,255,255,0.8)');
      grd.addColorStop(1, 'rgba(255,255,255,0)');
      g.fillStyle = grd;
      g.fillRect(0, 0, 64, 64);
    }
    const tex = new THREE.CanvasTexture(c);
    return tex;
  }
  const discTex = makeDiscTexture(false);
  const ringTex = makeDiscTexture(true);

  // Catalog stars in three brightness layers (constant screen size per layer).
  (function buildSky() {
    const layers = [
      { max: 2.0, size: 7 },
      { max: 3.5, size: 4.5 },
      { max: 6.0, size: 2.6 }
    ];
    let lo = -Infinity;
    for (const layer of layers) {
      const pos = [], col = [];
      for (let i = 0; i < fullCatalog.count; i++) {
        const m = fullCatalog.mag[i];
        if (m <= lo || m > layer.max) continue;
        const p = toScene([fullCatalog.vec[i * 3], fullCatalog.vec[i * 3 + 1], fullCatalog.vec[i * 3 + 2]])
          .multiplyScalar(SKY_RADIUS);
        pos.push(p.x, p.y, p.z);
        const b = Math.max(0.25, Math.min(1, 1.25 - m * 0.16));
        col.push(0.85 * b, 0.92 * b, b);
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      geo.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
      group.add(new THREE.Points(geo, new THREE.PointsMaterial({
        size: layer.size, map: discTex, vertexColors: true, transparent: true,
        depthWrite: false, sizeAttenuation: false, fog: false
      })));
      lo = layer.max;
    }
  })();

  // Faint celestial equator for orientation.
  (function buildEquator() {
    const pts = [];
    for (let k = 0; k <= 128; k++) {
      const a = (k / 128) * Math.PI * 2;
      pts.push(toScene([Math.cos(a), Math.sin(a), 0]).multiplyScalar(SKY_RADIUS * 0.99));
    }
    group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0x1e3a5f, transparent: true, opacity: 0.6, fog: false })));
  })();

  // Rig: everything defined in the camera body frame, oriented by the attitude.
  const rig = new THREE.Group();
  rig.matrixAutoUpdate = false;
  group.add(rig);

  (function buildSpacecraft() {
    const bus = new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.34, 0.4),
      new THREE.MeshStandardMaterial({ color: 0xb8860b, metalness: 0.7, roughness: 0.35 }));
    rig.add(bus);
    const panelMat = new THREE.MeshStandardMaterial({ color: 0x1e3a8a, metalness: 0.4, roughness: 0.3, emissive: 0x0b1a40 });
    for (const sgn of [-1, 1]) {
      const panel = new THREE.Mesh(new THREE.BoxGeometry(0.75, 0.02, 0.28), panelMat);
      panel.position.set(sgn * 0.56, 0, 0);
      rig.add(panel);
    }
    const baffleGeo = new THREE.CylinderGeometry(0.055, 0.075, 0.22, 20, 1, true);
    baffleGeo.rotateX(Math.PI / 2);
    const baffle = new THREE.Mesh(baffleGeo, new THREE.MeshStandardMaterial({
      color: 0x111827, metalness: 0.5, roughness: 0.6, side: THREE.DoubleSide
    }));
    baffle.position.set(0.1, -0.1, 0.31);
    rig.add(baffle);
  })();

  let fovObject = null;
  function rebuildFovPyramid(cam) {
    if (fovObject) {
      rig.remove(fovObject);
      fovObject.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); });
    }
    fovObject = new THREE.Group();
    const D = SKY_RADIUS * 0.97;
    const hx = (cam.width / 2) / cam.focalPx * D;
    const hy = (cam.height / 2) / cam.focalPx * D;
    const c = [[-hx, -hy, D], [hx, -hy, D], [hx, hy, D], [-hx, hy, D]].map((p) => new THREE.Vector3(...p));
    const o = new THREE.Vector3(0, 0, 0);
    const edges = [o, c[0], o, c[1], o, c[2], o, c[3], c[0], c[1], c[1], c[2], c[2], c[3], c[3], c[0]];
    fovObject.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(edges),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.8, fog: false })));
    // "Up" (image -Y = north at roll 0) tick on the far rectangle.
    fovObject.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-hx * 0.15, -hy, D), new THREE.Vector3(0, -hy * 1.15, D), new THREE.Vector3(hx * 0.15, -hy, D)
    ]), new THREE.LineBasicMaterial({ color: 0x38bdf8, fog: false })));
    const face = new THREE.BufferGeometry().setFromPoints([o, c[0], c[1], o, c[1], c[2], o, c[2], c[3], o, c[3], c[0]]);
    fovObject.add(new THREE.Mesh(face, new THREE.MeshBasicMaterial({
      color: 0x38bdf8, transparent: true, opacity: 0.05, side: THREE.DoubleSide, depthWrite: false, fog: false
    })));
    rig.add(fovObject);
  }

  // Markers on identified catalog stars.
  const idMarkerGeo = new THREE.BufferGeometry();
  const idMarkers = new THREE.Points(idMarkerGeo, new THREE.PointsMaterial({
    size: 16, map: ringTex, color: 0x10b981, transparent: true, depthWrite: false, sizeAttenuation: false, fog: false
  }));
  group.add(idMarkers);

  function applyAttitudeToRig(A) {
    const x = toScene(A[0]), y = toScene(A[1]), z = toScene(A[2]);
    rig.matrix.makeBasis(x, y, z);
    rig.matrixWorldNeedsUpdate = true;
  }

  /* ---------------------------------------------------------------------
     Sensor frame display
     --------------------------------------------------------------------- */
  const canvas = document.getElementById('tracker-canvas');
  const ctx = canvas.getContext('2d');
  const frameData = ctx.createImageData(canvas.width, canvas.height);

  function drawFrame(image, cam, det, result, A) {
    const W = cam.width, S = canvas.width, f = W / S;
    const bg = det.background;
    const k = 3 * Math.max(det.noise, 1);
    const norm = Math.asinh(cam.fullWell / k);
    const px = frameData.data;
    for (let y = 0; y < S; y++) {
      for (let x = 0; x < S; x++) {
        // Max-pool so single-pixel-wide star cores survive downsampling.
        let m = 0;
        for (let dy = 0; dy < f; dy++) for (let dx = 0; dx < f; dx++) {
          const v = image[(y * f + dy) * W + x * f + dx];
          if (v > m) m = v;
        }
        const t = Math.max(0, Math.asinh((m - bg) / k) / norm);
        const g = Math.min(255, Math.round(255 * Math.pow(t, 0.8)));
        const o = (y * S + x) * 4;
        px[o] = g; px[o + 1] = g; px[o + 2] = Math.min(255, g + 6); px[o + 3] = 255;
      }
    }
    ctx.putImageData(frameData, 0, 0);

    // Boresight crosshair
    ctx.strokeStyle = 'rgba(56,189,248,0.35)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(S / 2 - 10, S / 2); ctx.lineTo(S / 2 + 10, S / 2);
    ctx.moveTo(S / 2, S / 2 - 10); ctx.lineTo(S / 2, S / 2 + 10);
    ctx.stroke();

    // Detections and identifications
    const idByDet = new Map();
    if (result) for (const m of result.matches) idByDet.set(m.det, m.cat);
    ctx.font = '600 19px ' + getComputedStyle(document.body).getPropertyValue('--font-mono');
    det.stars.forEach((d, n) => {
      const x = d.u / f, y = d.v / f;
      const identified = result && result.ok && idByDet.has(n);
      ctx.strokeStyle = identified ? '#10b981' : '#f59e0b';
      ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.arc(x, y, identified ? 12 : 9, 0, Math.PI * 2); ctx.stroke();
      if (identified && n < 10) {
        const c = idByDet.get(n);
        const hip = idCatalog.hip[c];
        const label = idCatalog.names[hip] || `HIP ${hip}`;
        ctx.fillStyle = 'rgba(16,185,129,0.95)';
        ctx.fillText(label, x + 14, y - 8);
      }
    });

    // North / east compass from the TRUE attitude.
    const north = T.radecToVec(state.ra, Math.min(89.999, state.dec + 0.5));
    const east = T.radecToVec(state.ra + 0.5 / Math.max(0.01, Math.cos(state.dec * DEG)), state.dec);
    const c0 = { u: cam.cx, v: cam.cy }; // boresight is the image centre
    const drawArrow = (v, label, color) => {
      const p = T.project(cam, T.matVec(A, v));
      if (!p) return;
      const dx = p.u - c0.u, dy = p.v - c0.v, L = Math.hypot(dx, dy) || 1;
      const ox = 48, oy = S - 48;
      const ex = ox + dx / L * 32, ey = oy + dy / L * 32;
      ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ex, ey); ctx.stroke();
      ctx.fillText(label, ex + dx / L * 6 - 4, ey + dy / L * 6 + 4);
    };
    drawArrow(north, 'N', '#38bdf8');
    drawArrow(east, 'E', '#94a3b8');
  }

  /* ---------------------------------------------------------------------
     Capture & solve
     --------------------------------------------------------------------- */
  const $ = (id) => document.getElementById(id);
  const fmtArcsec = (rad) => `${(rad / ARCSEC).toFixed(2)}"`;
  const fmtPointing = (p) => `${p.ra.toFixed(3)}° / ${p.dec.toFixed(3)}° / ${p.roll.toFixed(3)}°`;

  function capture() {
    const cam = makeCam();
    const dbMs = ensureDatabase(cam);
    const A = T.attitudeFromPointing(state.ra, state.dec, state.roll);

    const t0 = performance.now();
    const { image } = T.renderImage(fullCatalog, cam, A, rng);
    const t1 = performance.now();
    const det = T.detectStars(image, cam.width, cam.height);
    const t2 = performance.now();
    const result = T.identify(det.stars, cam, idCatalog, pairDb);
    const t3 = performance.now();
    lastResult = result;

    drawFrame(image, cam, det, result, A);

    const status = $('trk-status');
    $('trk-true').textContent = fmtPointing({ ra: state.ra, dec: state.dec, roll: state.roll });
    $('trk-counts').textContent = `${det.stars.length} / ${result.ok ? result.matches.length : 0}`;
    $('trk-scale').textContent = `${T.pixelScaleArcsec(cam).toFixed(1)}"/px`;
    $('trk-time').textContent = `${(t1 - t0).toFixed(0)} / ${(t2 - t1).toFixed(0)} / ${(t3 - t2).toFixed(1)} ms` +
      (dbMs ? ` (+db ${dbMs.toFixed(0)})` : '');

    const positions = [];
    if (result.ok) {
      const err = T.attitudeErrorComponents(result.A, A);
      const correct = err.total < 60 * ARCSEC;
      status.className = 'tracker-status ' + (correct ? 'ok' : 'fail');
      status.textContent = correct
        ? `ATTITUDE SOLVED · ${result.matches.length} STARS`
        : `DEGRADED / FALSE (${(err.total / ARCSEC).toFixed(0)}″ off)`;
      $('trk-est').textContent = fmtPointing(T.pointingFromAttitude(result.A));
      $('trk-err-xb').textContent = fmtArcsec(err.crossBoresight);
      $('trk-err-roll').textContent = fmtArcsec(err.roll);
      $('trk-resid').textContent = `${fmtArcsec(result.residualRms)} (${(result.residualRms / ARCSEC / T.pixelScaleArcsec(cam)).toFixed(3)} px)`;
      for (const m of result.matches) {
        const c = m.cat;
        const p = toScene([idCatalog.vec[c * 3], idCatalog.vec[c * 3 + 1], idCatalog.vec[c * 3 + 2]]).multiplyScalar(SKY_RADIUS * 0.985);
        positions.push(p.x, p.y, p.z);
      }
    } else {
      status.className = 'tracker-status fail';
      status.textContent = `LOST · ${result.reason || 'no solution'}`;
      for (const id of ['trk-est', 'trk-err-xb', 'trk-err-roll', 'trk-resid']) $(id).textContent = '–';
    }
    idMarkerGeo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    idMarkerGeo.computeBoundingSphere();
  }

  /* ---------------------------------------------------------------------
     Monte Carlo campaign (chunked so the UI stays responsive)
     --------------------------------------------------------------------- */
  function runMonteCarlo() {
    if (state.mcRunning) return;
    state.mcRunning = true;
    const btn = $('btn-trk-mc');
    btn.disabled = true;
    const cam = makeCam();
    ensureDatabase(cam);
    const mcRng = T.makeRng(12345);
    const N = 100;
    const stats = { solved: 0, wrong: 0, lost: 0, xb: [], roll: [], idMs: [] };
    let n = 0;

    const pct = (arr, p) => {
      if (!arr.length) return NaN;
      const s = arr.slice().sort((a, b) => a - b);
      return s[Math.min(s.length - 1, Math.floor(p * s.length))];
    };
    const mean = (arr) => arr.reduce((a, b) => a + b, 0) / Math.max(1, arr.length);

    const step = () => {
      for (let k = 0; k < 4 && n < N; k++, n++) {
        const A = T.attitudeFromPointing(mcRng() * 360, Math.asin(2 * mcRng() - 1) / DEG, mcRng() * 360);
        const { image } = T.renderImage(fullCatalog, cam, A, mcRng);
        const det = T.detectStars(image, cam.width, cam.height);
        const t = performance.now();
        const r = T.identify(det.stars, cam, idCatalog, pairDb);
        stats.idMs.push(performance.now() - t);
        if (!r.ok) { stats.lost++; continue; }
        const e = T.attitudeErrorComponents(r.A, A);
        if (e.total > 60 * ARCSEC) { stats.wrong++; continue; }
        stats.solved++;
        stats.xb.push(e.crossBoresight / ARCSEC);
        stats.roll.push(e.roll / ARCSEC);
      }
      $('trk-mc').textContent = `Running… ${n}/${N}`;
      if (n < N) { setTimeout(step, 0); return; }
      $('trk-mc').innerHTML =
        `Success: <b style="color:var(--success)">${stats.solved}%</b> · lost ${stats.lost} · false ${stats.wrong}<br>` +
        `Cross-boresight: mean ${mean(stats.xb).toFixed(2)}" · p95 ${pct(stats.xb, 0.95).toFixed(2)}"<br>` +
        `Roll: mean ${mean(stats.roll).toFixed(2)}" · p95 ${pct(stats.roll, 0.95).toFixed(2)}"<br>` +
        `ID time: mean ${mean(stats.idMs).toFixed(1)} ms · max ${Math.max(...stats.idMs).toFixed(1)} ms<br>` +
        `<span style="opacity:0.7">FOV ${state.fov}°, ${state.exposureMs} ms, RN ${state.readNoise} e⁻, ${state.hotPixels} hot px, V≤${state.idMag}</span>`;
      state.mcRunning = false;
      btn.disabled = false;
    };
    step();
  }

  /* ---------------------------------------------------------------------
     Controls
     --------------------------------------------------------------------- */
  const sliders = {
    ra: { id: 'slider-trk-ra', label: 'val-trk-ra', fmt: (v) => `${v.toFixed(1)}°` },
    dec: { id: 'slider-trk-dec', label: 'val-trk-dec', fmt: (v) => `${v.toFixed(1)}°` },
    roll: { id: 'slider-trk-roll', label: 'val-trk-roll', fmt: (v) => `${v.toFixed(1)}°` },
    fov: { id: 'slider-trk-fov', label: 'val-trk-fov', fmt: (v) => `${v}°` },
    exposureMs: { id: 'slider-trk-exp', label: 'val-trk-exp', fmt: (v) => `${v} ms` },
    readNoise: { id: 'slider-trk-noise', label: 'val-trk-noise', fmt: (v) => `${v} e⁻` },
    hotPixels: { id: 'slider-trk-hot', label: 'val-trk-hot', fmt: (v) => `${v}` },
    idMag: { id: 'slider-trk-mag', label: 'val-trk-mag', fmt: (v) => `V ≤ ${v.toFixed(1)}` }
  };

  function syncSliders() {
    for (const [key, s] of Object.entries(sliders)) {
      $(s.id).value = state[key];
      $(s.label).textContent = s.fmt(state[key]);
    }
  }

  function updateRig() {
    const cam = makeCam();
    applyAttitudeToRig(T.attitudeFromPointing(state.ra, state.dec, state.roll));
    if (!fovObject || fovObject.userData.fov !== state.fov) {
      rebuildFovPyramid(cam);
      fovObject.userData.fov = state.fov;
    }
  }

  for (const [key, s] of Object.entries(sliders)) {
    const el = $(s.id);
    el.addEventListener('input', () => {
      state[key] = parseFloat(el.value);
      $(s.label).textContent = s.fmt(state[key]);
      updateRig();
    });
    // Capture on release so dragging stays smooth.
    el.addEventListener('change', () => capture());
  }

  const TARGETS = {
    orion: { ra: 83.8, dec: -1.0, roll: 0 },
    ursa: { ra: 178.0, dec: 55.0, roll: 0 },
    crux: { ra: 187.0, dec: -60.0, roll: 0 }
  };
  document.querySelectorAll('#tracker-controls [data-target]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const t = btn.dataset.target;
      if (t === 'random') {
        state.ra = +(Math.random() * 360).toFixed(1);
        state.dec = +(Math.asin(2 * Math.random() - 1) / DEG).toFixed(1);
        state.roll = +(Math.random() * 360).toFixed(1);
      } else {
        Object.assign(state, TARGETS[t]);
      }
      syncSliders();
      updateRig();
      capture();
      frameCameraOnRig();
    });
  });

  $('btn-trk-capture').addEventListener('click', () => { capture(); playHumSound(660, 0.12); });
  $('btn-trk-mc').addEventListener('click', runMonteCarlo);
  $('btn-trk-auto').addEventListener('click', () => {
    state.auto = !state.auto;
    const b = $('btn-trk-auto');
    b.textContent = `🛰️ Auto Slew & Track: ${state.auto ? 'ON' : 'OFF'}`;
    b.style.background = state.auto ? 'rgba(16, 185, 129, 0.2)' : '';
    b.style.borderColor = state.auto ? 'var(--success)' : '';
    b.style.color = state.auto ? 'var(--success)' : '';
  });

  /** Places the viewer behind and slightly above the spacecraft, looking down the boresight. */
  function frameCameraOnRig() {
    const A = T.attitudeFromPointing(state.ra, state.dec, state.roll);
    const z = toScene(A[2]), up = toScene(A[1]).negate();
    camera.position.copy(z.multiplyScalar(-5.2).add(up.multiplyScalar(2.2)));
    controls.target.set(0, 0, 0);
  }

  /* ---------------------------------------------------------------------
     Mode lifecycle (called from switchMode / animate in index.html)
     --------------------------------------------------------------------- */
  let initialized = false;
  window.TrackerMode = {
    activate() {
      group.visible = true;
      controls.maxDistance = 12;
      syncSliders();
      updateRig();
      frameCameraOnRig();
      if (!initialized) { capture(); initialized = true; }
    },
    deactivate() {
      group.visible = false;
      state.auto = false;
      $('btn-trk-auto').textContent = '🛰️ Auto Slew & Track: OFF';
      $('btn-trk-auto').style.cssText = '';
    },
    update(dt) {
      if (!state.auto || state.mcRunning) return;
      const t = performance.now() / 1000;
      state.ra = (state.ra + dt * 2.0 + 360) % 360;
      state.dec = Math.max(-89, Math.min(89, state.dec + Math.sin(t * 0.21) * dt * 1.5));
      state.roll = (state.roll + dt * 3.0) % 360;
      syncSliders();
      updateRig();
      state.autoTimer += dt;
      if (state.autoTimer > 0.5) { state.autoTimer = 0; capture(); }
    },
    capture,
    get lastResult() { return lastResult; },
    state
  };
})();
