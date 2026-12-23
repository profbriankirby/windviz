// windviz live view -- the page's script (served by windviz.live.server).
//
// 1. Fetch the scene (meshes, rotor placement) and the setup (signals, settings, x-y charts,
//    capabilities).
// 2. Build the turbine as a hierarchy of groups, so each motion is one rotation:
//      yaw    (about the tower axis z: the nacelle's compass heading) -> nacelle and rotor
//      rotor  (at the hub center, shaft tilt about y)   -> hub and spinning group
//      spin   (about the shaft x: 90 deg - psi)         -> one group per blade
//      blade k (about x: -360 k / B deg) -> cone (about y: -cone) -> pitch (about z: -pitch)
//    (the turbine frames and signs are those of windviz.live.mesh's header: x downwind)
// 3. Compass: the scene is east-north-up (x east, y north, z up).  The source's yaw_deg is the
//    NACELLE POSITION, the compass direction the rotor faces (SCADA convention, degrees clockwise
//    from north); aligned with the wind it equals the direction the wind comes FROM.  The rotor
//    faces the turbine frame's -x, so the yaw group turns by
//        a = atan2(-cos(phi), -sin(phi))       (phi = nacelle position)
//    which maps -x onto the compass heading (sin phi, cos phi).
// 4. Receive frames (~30 per second) from /stream; between frames the rotor keeps turning at the
//    frame's rate, so the motion is smooth at the screen's refresh rate.
// 5. Layout: turbine top left, time-history strips below it (one shared time axis), right column
//    with controls, the signal table (check to plot), x-y operating charts, capabilities, notes.
//    The dividers drag; F toggles the turbine alone.
// Every number shown comes from Python; this script only draws.

import * as THREE from 'three';
import { OrbitControls } from '/static/OrbitControls.js';

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;

// Greek letters for signal symbols written in ASCII (e.g. "Omega", "psi_1", "V_tip", "C_P")
const GREEK = { Omega: 'Ω', omega: 'ω', psi: 'ψ', lambda: 'λ', beta: 'β',
                theta: 'θ', gamma: 'γ', alpha: 'α', rho: 'ρ', sigma: 'σ',
                epsilon: 'ε', tau: 'τ', phi: 'φ', Delta: 'Δ', eta: 'η' };
function symbolParts(sym) {            // "V_tip" -> ["V", "tip"]
  if (!sym) return ['', ''];
  const i = sym.indexOf('_');
  const a = i < 0 ? sym : sym.slice(0, i), b = i < 0 ? '' : sym.slice(i + 1);
  return [GREEK[a] || a, b ? (GREEK[b] || b) : ''];
}
function symbolHTML(sym) {
  const [a, b] = symbolParts(sym);
  return a ? '<i>' + a + '</i>' + (b ? '<sub>' + b + '</sub>' : '') : '';
}
// a label "name symbol [unit]" on a canvas, symbol in italics with its subscript
function drawLabel(g, x, y, label, sym, unit, size = 12) {
  g.font = size + 'px Georgia';
  g.fillText(label + ' ', x, y); x += g.measureText(label + ' ').width;
  const [a, b] = symbolParts(sym);
  if (a) {
    g.font = 'italic ' + size + 'px Georgia'; g.fillText(a, x, y); x += g.measureText(a).width;
    if (b) { g.font = (size - 3) + 'px Georgia'; g.fillText(b, x, y + 3); x += g.measureText(b).width + 2; }
  }
  if (unit) { g.font = size + 'px Georgia'; g.fillText(' [' + unit + ']', x, y); x += g.measureText(' [' + unit + ']').width; }
  return x;
}
function fmt(v) {
  if (v === null || v === undefined || Number.isNaN(v)) return 'n/a';
  const a = Math.abs(v);
  return a >= 1000 ? v.toFixed(0) : a >= 100 ? v.toFixed(1) : a >= 1 ? v.toFixed(2) : a === 0 ? '0' : v.toPrecision(3);
}
const heading = (phiDeg) => Math.atan2(-Math.cos(phiDeg * DEG), -Math.sin(phiDeg * DEG));

// ---------------------------------------------------------------------------
// 1. Scene
// ---------------------------------------------------------------------------
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.insertBefore(renderer.domElement, view.firstChild);
const scene3 = new THREE.Scene();
scene3.background = new THREE.Color(0xcfe0ee);
scene3.fog = new THREE.Fog(0xcfe0ee, 1, 2e5);         // distances set in buildTurbine
const camera = new THREE.PerspectiveCamera(35, 1, 0.5, 50000);
camera.up.set(0, 0, 1);                                   // z is up
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;

const hemi = new THREE.HemisphereLight(0xffffff, 0x8a7f70, 1.1);
hemi.position.set(0, 0, 1);
scene3.add(hemi);
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
scene3.add(sun);

function geometry(m) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(m.v, 3));
  g.setIndex(m.f);
  g.computeVertexNormals();
  return g;
}
function material(color, opts = {}) {
  return new THREE.MeshStandardMaterial(Object.assign({ color, roughness: 0.55, metalness: 0.05,
                                                        side: THREE.DoubleSide }, opts));
}
function textSprite(text, color, worldSize) {
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const g = c.getContext('2d');
  g.font = 'bold 96px Georgia'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.lineWidth = 10; g.strokeStyle = 'rgba(255,255,255,0.85)'; g.strokeText(text, 64, 68);
  g.fillStyle = color; g.fillText(text, 64, 68);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthWrite: false }));
  sp.scale.set(worldSize, worldSize, 1);
  return sp;
}

let S = null, setup = null;
const T = { yaw: new THREE.Group(), rotor: new THREE.Group(), spin: new THREE.Group(), pitch: [] };
const scenery = new THREE.Group();       // the person and the bus, placed once beside the tower base
let sceneryPlaced = false;
let yawNow = 225;                         // nacelle position (deg), updated from the frames

function buildTurbine(sc) {
  const m = sc.meshes;
  const R = sc.R_m, H = sc.hub_height_m, L = Math.max(R, H);
  // ground or sea, with a 50-m grid for scale
  const size = 60 * L;                                    // far enough that the edge sinks into the fog
  scene3.fog.near = 6 * L; scene3.fog.far = 28 * L;
  if (sc.offshore) {
    const sea = new THREE.Mesh(new THREE.PlaneGeometry(size, size),
                               material(0x2f6f8f, { transparent: true, opacity: 0.8, roughness: 0.25 }));
    scene3.add(sea);
  } else {
    const land = new THREE.Mesh(new THREE.PlaneGeometry(size, size), material(0x7f9f6a, { roughness: 0.95 }));
    land.position.z = sc.ground_z_m;
    scene3.add(land);
  }
  const gsize = 50 * Math.ceil(8 * L / 50);               // 50-m grid near the turbine only
  const grid = new THREE.GridHelper(gsize, gsize / 50, 0x335566, 0x557788);
  grid.rotation.x = Math.PI / 2;                          // GridHelper lies in x-z: turn it to x-y
  grid.position.z = sc.ground_z_m + 0.05;
  grid.material.opacity = 0.25; grid.material.transparent = true;
  scene3.add(grid);
  // compass rose on the ground: N-S and E-W lines and the four letters
  const rc = 1.5 * L, zc = sc.ground_z_m + 0.3;
  const lines = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, -rc, zc), new THREE.Vector3(0, rc, zc),
    new THREE.Vector3(-rc, 0, zc), new THREE.Vector3(rc, 0, zc)]);
  scene3.add(new THREE.LineSegments(lines, new THREE.LineBasicMaterial({ color: 0x223344, transparent: true, opacity: 0.5 })));
  for (const [t, x, y, col] of [['N', 0, 1, '#b03a2e'], ['E', 1, 0, '#223344'], ['S', 0, -1, '#223344'], ['W', -1, 0, '#223344']]) {
    const sp = textSprite(t, col, 0.16 * L);
    sp.position.set(1.12 * rc * x, 1.12 * rc * y, zc + 0.08 * L);
    scene3.add(sp);
  }
  // a 1.8-m person and a 12-m bus at the tower base, for scale (turbine frame; turned on the first frame)
  const person = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.25, 1.8, 12), material(0xc0392b));
  person.rotation.x = Math.PI / 2;
  person.position.set(-0.12 * R - 3, -0.08 * R - 2, sc.ground_z_m + 0.9);
  const bus = new THREE.Mesh(new THREE.BoxGeometry(12, 2.5, 3.2), material(0xf1c40f));
  bus.position.set(-0.12 * R - 7, -0.08 * R - 10, sc.ground_z_m + 1.6);
  if (!sc.offshore) { scenery.add(person); scenery.add(bus); scene3.add(scenery); }

  scene3.add(new THREE.Mesh(geometry(m.tower), material(0xececea)));
  if (m.monopile) scene3.add(new THREE.Mesh(geometry(m.monopile), material(0xd8b636)));
  scene3.add(T.yaw);
  T.yaw.add(new THREE.Mesh(geometry(m.nacelle), material(0xe2e4e6)));
  T.rotor.position.set(...sc.hub_center_m);
  T.rotor.rotation.y = sc.tilt_deg * DEG;                 // shaft uptilt
  T.yaw.add(T.rotor);
  T.rotor.add(new THREE.Mesh(geometry(m.hub), material(0xd6d9dc)));
  T.rotor.add(T.spin);
  const bladeGeo = geometry(m.blade);
  const bladeMat = material(0xf7f7f2);
  for (let k = 0; k < sc.B; k++) {
    const az = new THREE.Group(); az.rotation.x = -2 * Math.PI * k / sc.B;
    const cone = new THREE.Group(); cone.rotation.y = -sc.cone_deg * DEG;
    const pitch = new THREE.Group();
    pitch.add(new THREE.Mesh(bladeGeo, bladeMat));
    cone.add(pitch); az.add(cone); T.spin.add(az);
    T.pitch.push(pitch);
  }
  sun.position.set(-1.0 * size, -0.6 * size, 1.2 * size);
  T.yaw.rotation.z = heading(yawNow);
  setView('three_quarter');
}

// camera presets.  "To the wind" views are set in the turbine frame (x downwind) and turned with
// the nacelle; N, E, S, W look from that compass point toward the tower.
let currentView = 'three_quarter';
function setView(name) {
  currentView = name;
  const R = S.R_m, H = S.hub_height_m, zg = S.ground_z_m;
  const bottom = S.offshore ? -0.15 * H : zg;              // offshore: show the monopile at the waterline
  const top = H + R, mid = bottom + 0.5 * (top - bottom);
  const dist = 1.45 * (top - bottom) / (2 * Math.tan(camera.fov * DEG / 2)) * Math.max(1, 1.2 / camera.aspect);
  const a = heading(yawNow), ca = Math.cos(a), sa = Math.sin(a);
  const turn = (v) => new THREE.Vector3(ca * v.x - sa * v.y, sa * v.x + ca * v.y, v.z);   // turbine frame -> compass frame
  const hc = turn(new THREE.Vector3(...S.hub_center_m));
  const target = new THREE.Vector3(0, 0, mid);
  let pos;
  const fixed = { N: [0, 1], E: [1, 0], S: [0, -1], W: [-1, 0] }[name];
  if (fixed) pos = new THREE.Vector3(fixed[0] * dist, fixed[1] * dist, mid);
  else if (name === 'upwind') pos = turn(new THREE.Vector3(-dist, 0, mid));
  else if (name === 'side') pos = turn(new THREE.Vector3(0, -dist, mid));
  else if (name === 'hub') { target.copy(hc); pos = hc.clone().add(turn(new THREE.Vector3(-1.3 * R, -0.9 * R, 0.3 * R))); }
  else if (name === 'ground') { pos = turn(new THREE.Vector3(-1.5 * R, -1.7 * R, zg + 1.7)); target.set(0, 0, H); }   // eye height 1.7 m
  else pos = turn(new THREE.Vector3(-0.88 * dist, -0.47 * dist, mid + 0.08 * dist));
  camera.position.copy(pos);
  controls.target.copy(target);
  controls.update();
}
document.querySelectorAll('#views button[data-view]').forEach((b) => b.onclick = () => setView(b.dataset.view));

// the corner compass: north (red) and where the wind blows to (blue), as seen by the camera
function drawCompass(windFromDeg) {
  const c = $('compass'), g = c.getContext('2d'), s = 48;
  g.clearRect(0, 0, 96, 96);
  g.fillStyle = 'rgba(255,255,255,0.75)'; g.beginPath(); g.arc(s, s, 46, 0, 2 * Math.PI); g.fill();
  const f = new THREE.Vector3().subVectors(controls.target, camera.position);
  const fx = f.x, fy = f.y, n = Math.hypot(fx, fy) || 1;
  // screen up = horizontal forward (fx, fy); screen right = (fy, -fx)
  const toScreen = (ex, ny) => [(ex * fy - ny * fx) / n, (ex * fx + ny * fy) / n];
  const arrow = (vx, vy, len, col, w) => {
    g.strokeStyle = col; g.fillStyle = col; g.lineWidth = w;
    const x1 = s + len * vx, y1 = s - len * vy, x0 = s - len * vx, y0 = s + len * vy;
    g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1, y1); g.stroke();
    const ang = Math.atan2(y1 - y0, x1 - x0);
    g.beginPath(); g.moveTo(x1, y1);
    g.lineTo(x1 - 9 * Math.cos(ang - 0.4), y1 - 9 * Math.sin(ang - 0.4));
    g.lineTo(x1 - 9 * Math.cos(ang + 0.4), y1 - 9 * Math.sin(ang + 0.4)); g.fill();
  };
  const [nx, ny] = toScreen(0, 1);
  g.font = 'bold 13px Georgia'; g.fillStyle = '#b03a2e'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('N', s + 38 * nx, s - 38 * ny);
  arrow(nx, ny, 26, '#b03a2e', 2);
  if (windFromDeg !== null && windFromDeg !== undefined) {
    const [wx, wy] = toScreen(-Math.sin(windFromDeg * DEG), -Math.cos(windFromDeg * DEG));   // blows toward
    arrow(wx, wy, 20, '#1f5f99', 3);
  }
}

// ---------------------------------------------------------------------------
// 2. Layout: draggable dividers, full screen, resizing
// ---------------------------------------------------------------------------
function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  if (w < 2 || h < 2) return;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  sizeCharts();
}
new ResizeObserver(resize).observe(view);
new ResizeObserver(() => sizeCharts()).observe($('band'));
function dragger(el, prop, horizontal) {
  el.onpointerdown = (e) => {
    el.setPointerCapture(e.pointerId);
    el.onpointermove = (ev) => {
      const frac = horizontal ? ev.clientX / window.innerWidth : ev.clientY / window.innerHeight;
      document.body.style.setProperty(prop, (100 * Math.min(0.85, Math.max(0.2, frac))).toFixed(1) + '%');
    };
    el.onpointerup = () => { el.onpointermove = null; };
  };
}
dragger($('vsplit'), '--left', true);
dragger($('hsplit'), '--top', false);
function toggleFull() { document.body.classList.toggle('full'); }
$('full').onclick = toggleFull;
window.addEventListener('keydown', (e) => {
  if ((e.key === 'f' || e.key === 'F') && !['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement.tagName)) toggleFull();
});

// ---------------------------------------------------------------------------
// 3. Frames from the engine
// ---------------------------------------------------------------------------
let last = null, lastWall = 0;
const hist = {};                       // channel key -> [[t, value, min, max], ...]
function onFrame(f) {
  last = f; lastWall = performance.now();
  const st = f.state, env = f.env || {};
  for (const [k, v] of Object.entries(st.values)) {
    const e = env[k];                  // min and max since the last frame (fast cycles at high speed)
    (hist[k] = hist[k] || []).push(e ? [st.t_s, v, e[0], e[1]] : [st.t_s, v]);
    if (hist[k].length > 40000) hist[k].splice(0, 10000);
  }
  $('play').textContent = f.paused ? 'Play' : 'Pause';
  if ($('speed') !== document.activeElement && parseFloat($('speed').value) !== f.speed) $('speed').value = String(f.speed);
  const slow = f.achieved && !f.paused && f.achieved < 0.9 * f.speed;
  $('status').textContent = 'simulated time ' + fmtTime(st.t_s) + '  |  ' +
    (f.paused ? 'paused' : 'running') + ' at ' + f.speed + ' x real time' +
    (slow ? ' (achieved ' + f.achieved.toFixed(f.achieved < 10 ? 1 : 0) + ' x: the model cannot keep up)' : '') +
    (f.speed > 1 ? '  |  rotor drawn at its real speed' : '');
  const err = $('error');
  const msgs = (f.error ? ['The source stopped: ' + f.error] : []).concat(f.warnings || []);
  err.hidden = msgs.length === 0;
  err.textContent = msgs.join('\n');
  for (const [k, v] of Object.entries(st.values)) {
    const el = document.querySelector('[data-val="' + k + '"]');
    if (el) el.textContent = fmt(v);
    // a setting the source also reports (e.g. the wind speed under a ramp): the slider follows it
    const sl = document.querySelector('input[data-input="' + k + '"]');
    if (sl && sl !== document.activeElement && v !== null) { sl.value = v; $('in_' + k).textContent = fmt(v); }
  }
  if (st.yaw_deg !== undefined && st.yaw_deg !== null) {
    const changed = Math.abs(st.yaw_deg - yawNow) > 1e-9;
    yawNow = st.yaw_deg;
    if (!sceneryPlaced) { scenery.rotation.z = heading(yawNow); sceneryPlaced = true; }
    if (changed && !['N', 'E', 'S', 'W'].includes(currentView) && controlsIdle) setView(currentView);
  }
}
let controlsIdle = true;                 // the camera follows the nacelle until the user orbits
controls.addEventListener('start', () => { controlsIdle = false; });
document.querySelectorAll('#views button[data-view]').forEach((b) => b.addEventListener('click', () => { controlsIdle = true; }));

let psiDraw = 90, lastAnim = performance.now();   // drawn azimuth of blade 1 (deg)
function animate() {
  requestAnimationFrame(animate);
  if (last && S) {
    const st = last.state;
    // The rotor is always drawn turning at its REAL rate (decision 9e): at real time the drawn
    // azimuth is the simulated one (extrapolated between frames, at most 0.25 s ahead); faster than
    // real time the simulation's azimuth races ahead, so the drawing keeps its own azimuth,
    // advanced by the current Omega x wall-clock time.
    const nowWall = performance.now();
    const wallDt = Math.min((nowWall - lastAnim) / 1000, 0.25);
    lastAnim = nowWall;
    const running = !(last.paused || last.error);
    if (last.speed <= 1) {
      const dt = running ? Math.min((nowWall - lastWall) / 1000, 0.25) : 0;
      psiDraw = st.psi_deg + st.omega_deg_s * dt;
    } else if (running) {
      psiDraw = (psiDraw + st.omega_deg_s * wallDt) % 360;
    }
    T.spin.rotation.x = (90 - psiDraw) * DEG;
    T.yaw.rotation.z = heading(yawNow);
    st.pitch_deg.forEach((p, k) => { if (T.pitch[k]) T.pitch[k].rotation.z = -p * DEG; });
    const v = st.values;
    $('overlay').textContent = S.title + '\n' +
      'rotor speed ' + fmt(v.rpm ?? 0) + ' rpm   pitch ' + fmt(st.pitch_deg[0]) + ' deg' +
      (v.U !== undefined ? '\nwind ' + fmt(v.U) + ' m/s' : '') +
      (v.power_MW !== undefined ? '   power ' + fmt(v.power_MW) + ' MW' : '') +
      (v.region !== undefined ? '   ' + ({0: 'parked', 2: 'region 2 (below rated)', 3: 'region 3 (above rated)'}[v.region] ?? ('region ' + v.region)) : '') +
      '\nnacelle position ' + fmt(yawNow) + ' deg';
    drawCompass(st.wind_from_deg ?? yawNow);
  }
  controls.update();
  renderer.render(scene3, camera);
  drawCharts();
  drawXY();
}

// ---------------------------------------------------------------------------
// 4. Right column: controls, signal table, capabilities, notes
// ---------------------------------------------------------------------------
function post(msg) {
  return fetch('/control', { method: 'POST', body: JSON.stringify(msg) }).then((r) => r.json());
}
$('play').onclick = () => post({ cmd: last && last.paused ? 'play' : 'pause' });
$('reset').onclick = () => { for (const k in hist) hist[k] = []; post({ cmd: 'reset' }); };
$('speed').onchange = (e) => post({ cmd: 'speed', value: parseFloat(e.target.value) });

function buildSidebar() {
  $('title').textContent = S.title;
  $('facts').innerHTML = S.facts.map(([a, b]) => '<tr><td>' + a + '</td><td>' + b + '</td></tr>').join('');
  $('inputs').innerHTML = '';
  for (const inp of setup.inputs) {
    const d = document.createElement('div'); d.className = 'input';
    d.innerHTML = '<div class="chan"><span>' + inp.label + (inp.unit ? ' [' + inp.unit + ']' : '') + '</span><span class="val" id="in_' +
      inp.key + '">' + inp.value + '</span></div><input type="range" min="' + inp.min + '" max="' + inp.max +
      '" step="' + inp.step + '" value="' + inp.value + '" data-input="' + inp.key + '">';
    const r = d.querySelector('input');
    let pending = null;
    r.oninput = () => {
      $('in_' + inp.key).textContent = r.value;
      clearTimeout(pending);
      pending = setTimeout(() => post({ cmd: 'set', key: inp.key, value: parseFloat(r.value) }), 30);
    };
    $('inputs').appendChild(d);
  }
  // the signal table, grouped by the family that provides each signal
  const rows = [];
  let fam = null;
  for (const [k, c] of Object.entries(setup.channels)) {
    if ((c.family || '') !== fam) {
      fam = c.family || '';
      rows.push('<tr class="fam"><td colspan="3">' + (setup.families && setup.families[fam] ? setup.families[fam] : fam) + '</td></tr>');
    }
    rows.push('<tr><td><label><input type="checkbox" data-chan="' + k + '"> ' + c.label + ' ' + symbolHTML(c.sym) +
      '</label></td><td class="val" data-val="' + k + '">-</td><td class="unit">' + c.unit + '</td></tr>');
  }
  $('channels').innerHTML = rows.join('');
  document.querySelectorAll('[data-chan]').forEach((cb) => cb.onchange = () => chooseChart(cb));
  // the first eight available signals: the source's own choice, then the usual order, then the rest
  const order = (setup.plot_first || []).concat(PREFERRED, Object.keys(setup.channels));
  for (const k of order) {
    if (chosen.length >= MAX_CHARTS) break;
    if (setup.channels[k] && !chosen.some((c) => c.k === k)) chosen.push({ k: k, user: false });
  }
  syncChecks();
  rebuildCharts();
  buildXY();
  const caps = setup.capabilities;
  const labels = Object.fromEntries((caps.all || []).map(([k, l]) => [k, l]));
  $('caps').innerHTML = caps.on.map((k) => '<div class="cap-on">&#10003; ' + (labels[k] || k) + '</div>').join('') +
    caps.next.map(([k, lab, miss]) => '<div class="cap-next">next: ' + lab + ' (' +
      (miss.length ? 'needs ' + miss.join(', ') : 'coming in a later windviz') + ')</div>').join('');
  $('notes').innerHTML = S.notes.concat(setup.notes || []).map((n) => '<li>' + n + '</li>').join('');
}

// ---------------------------------------------------------------------------
// 5. Time-history strips (below the turbine): one shared time axis, magnitudes from zero
// ---------------------------------------------------------------------------
// Up to MAX_CHARTS charts in a grid of 2 columns (4 rows x 2), row by row; all share one time
// axis, labeled on the bottom row only.  The window is (window at real time) x speed, so traces
// cross the screen at the same pace at any speed (decision 9e).  At high speed each point carries
// the min and max since the previous frame, drawn as a light band under the line.
let charts = [];
const MAX_CHARTS = 8;
const PREFERRED = ['U', 'power_MW', 'rpm', 'pitch', 'Cp', 'thrust_kN', 'lambda', 'region'];
let chosen = [];                         // [{k, user}] in chart order; user: checked by hand
function syncChecks() {
  document.querySelectorAll('[data-chan]').forEach((cb) => { cb.checked = chosen.some((c) => c.k === cb.dataset.chan); });
}
function chooseChart(cb) {
  const k = cb.dataset.chan;
  if (cb.checked) {
    if (chosen.length >= MAX_CHARTS) {   // full: drop the oldest chart not chosen by hand
      let i = chosen.findIndex((c) => !c.user);
      if (i < 0) i = 0;
      chosen.splice(i, 1);
    }
    chosen.push({ k: k, user: true });
  } else {
    chosen = chosen.filter((c) => c.k !== k);
  }
  syncChecks();
  rebuildCharts();
}
function rebuildCharts() {
  $('charts').innerHTML = '';
  charts = [];
  for (const c of chosen) {
    const cv = document.createElement('canvas');
    $('charts').appendChild(cv);
    charts.push([c.k, cv]);
  }
  sizeCharts();
}
function sizeCharts() {
  const cols = 2, rows = Math.max(1, Math.ceil(charts.length / cols));
  const W = $('charts').clientWidth - 8 - 6;
  const w = Math.max(160, Math.floor(W / cols));
  const avail = $('band').clientHeight - $('bandhead').offsetHeight - 4;
  const h = Math.max(70, Math.floor(avail / Math.max(rows, 4)));
  for (const [, c] of charts) {
    c.width = w * devicePixelRatio; c.height = h * devicePixelRatio;
    c.style.width = w + 'px'; c.style.height = h + 'px';
  }
}
function fmtTime(t) {                      // 42 s, 12.5 min, 3.2 h
  if (t < 120) return t.toFixed(t < 10 ? 1 : 0) + ' s';
  if (t < 7200) return (t / 60).toFixed(t < 600 ? 1 : 0) + ' min';
  return (t / 3600).toFixed(1) + ' h';
}
function drawCharts() {
  const speed = last ? last.speed : 1;
  const win = parseFloat($('window').value) * speed;
  $('winlabel').textContent = speed > 1 ? 'x ' + speed + ' (speed) = ' + fmtTime(win) + ' shown' : '';
  let tEnd = 0;
  for (const [k] of charts) { const h = hist[k] || []; if (h.length) tEnd = Math.max(tEnd, h[h.length - 1][0]); }
  const t0 = Math.max(0, tEnd - win);
  const n = charts.length, firstBottom = n - (n % 2 === 0 ? 2 : 1);
  charts.forEach(([k, c], idx) => {
    const g = c.getContext('2d'), s = devicePixelRatio;
    const ch = setup.channels[k], h = hist[k] || [];
    const bottom = idx >= firstBottom;
    g.setTransform(s, 0, 0, s, 0, 0);
    const w = c.width / s, hh = c.height / s, L = 50, B = bottom ? 18 : 6, top = 18;
    g.clearRect(0, 0, w, hh);
    const pts = h.filter((p) => p[0] >= t0 && p[1] !== null);
    let lo = 0, hi = 0;
    for (const p of pts) {
      lo = Math.min(lo, p[1], p.length > 2 ? p[2] : p[1]);
      hi = Math.max(hi, p[1], p.length > 2 ? p[3] : p[1]);
    }
    if (hi - lo < 1e-12) hi = lo + 1;
    hi += 0.05 * (hi - lo);
    const X = (t) => L + (w - L - 8) * (t - t0) / Math.max(win, 1e-9);
    const Y = (v) => top + (hh - top - B) * (1 - (v - lo) / (hi - lo));
    g.strokeStyle = '#e3e7eb'; g.lineWidth = 1; g.beginPath();      // light time grid every 1/5 window
    for (let i = 1; i < 5; i++) { const x = L + (w - L - 8) * i / 5; g.moveTo(x, top); g.lineTo(x, hh - B); }
    g.stroke();
    g.strokeStyle = '#99a4ae'; g.beginPath(); g.moveTo(L, top); g.lineTo(L, hh - B); g.lineTo(w - 8, hh - B); g.stroke();
    g.fillStyle = '#34495e'; g.font = '11px Georgia'; g.textAlign = 'right';
    g.fillText(fmt(hi), L - 4, top + 4); g.fillText(fmt(lo), L - 4, hh - B);
    g.textAlign = 'left';
    if (bottom) {                                       // time labels on the bottom row only
      g.fillText(fmtTime(t0), L, hh - 4);
      g.textAlign = 'right'; g.fillText('time ' + fmtTime(tEnd), w - 8, hh - 4); g.textAlign = 'left';
    }
    drawLabel(g, L + 4, 13, ch.label, ch.sym, ch.unit);
    // min-max envelope (fast cycles); a point without one (the signal did not change during
    // that frame) closes the band to the line there, so the band never bridges a quiet stretch
    const band = pts.map((p) => (p.length > 2 ? p : [p[0], p[1], p[1], p[1]]));
    if (pts.some((p) => p.length > 2) && band.length > 1) {
      g.fillStyle = 'rgba(31,95,153,0.18)'; g.beginPath();
      band.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[3])) : g.moveTo(X(p[0]), Y(p[3]))));
      for (let i = band.length - 1; i >= 0; i--) g.lineTo(X(band[i][0]), Y(band[i][2]));
      g.closePath(); g.fill();
    }
    g.strokeStyle = '#1f5f99'; g.lineWidth = 2; g.beginPath();
    pts.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
    g.stroke();
    if (pts.length) {                                  // the newest value as a dot, with its number
      const p = pts[pts.length - 1];
      g.fillStyle = '#1f5f99'; g.beginPath(); g.arc(X(p[0]), Y(p[1]), 3, 0, 2 * Math.PI); g.fill();
    }
  });
}

// ---------------------------------------------------------------------------
// 6. x-y operating charts (right column): fixed curves from the setup, the current state as a dot
//    with a short fading trail.  setup.xy = [{key, title, x: {label, sym, unit, chan}, y: {...},
//    curves: [{label, x: [...], y: [...]}]}]
// ---------------------------------------------------------------------------
let xyCharts = [];
const trail = {};
function buildXY() {
  $('xy').innerHTML = '';
  xyCharts = [];
  const list = setup.xy || [];
  if (!list.length) { $('xy').innerHTML = '<div class="hint">none yet: they come with the steady operating point (families T and C)</div>'; return; }
  for (const spec of list) {
    const c = document.createElement('canvas');
    const w = Math.max(260, Math.min(460, $('xy').clientWidth - 4)), h = 210;
    c.width = w * devicePixelRatio; c.height = h * devicePixelRatio; c.style.width = w + 'px'; c.style.height = h + 'px';
    $('xy').appendChild(c);
    xyCharts.push([spec, c]);
    trail[spec.key] = [];
  }
}
function drawXY() {
  if (!last) return;
  const v = last.state.values;
  for (const [spec, c] of xyCharts) {
    const g = c.getContext('2d'), s = devicePixelRatio, w = c.width / s, hh = c.height / s;
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, w, hh);
    const L = 46, B = 34, top = 32, Rm = 10;
    let xmax = 0, ymax = 0, xmin = 0, ymin = 0;
    for (const cv of spec.curves) {
      for (const x of cv.x) { xmax = Math.max(xmax, x); xmin = Math.min(xmin, x); }
      for (const y of cv.y) { if (y !== null) { ymax = Math.max(ymax, y); ymin = Math.min(ymin, y); } }
    }
    if (spec.x.max !== undefined) xmax = spec.x.max;
    if (spec.y.max !== undefined) ymax = spec.y.max;
    if (spec.y.min !== undefined) ymin = spec.y.min;
    ymax += 0.05 * (ymax - ymin || 1);
    const X = (x) => L + (w - L - Rm) * (x - xmin) / ((xmax - xmin) || 1);
    const Y = (y) => top + (hh - top - B) * (1 - (y - ymin) / ((ymax - ymin) || 1));
    g.strokeStyle = '#99a4ae'; g.lineWidth = 1; g.beginPath();
    g.moveTo(L, top); g.lineTo(L, hh - B); g.lineTo(w - Rm, hh - B); g.stroke();
    if (ymin < 0) { g.strokeStyle = '#d5dbe0'; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(w - Rm, Y(0)); g.stroke(); }
    g.fillStyle = '#34495e'; g.font = '11px Georgia'; g.textAlign = 'right';
    g.fillText(fmt(ymax), L - 3, top + 4); g.fillText(fmt(ymin), L - 3, hh - B);
    g.textAlign = 'center'; g.fillText(fmt(xmin), L, hh - B + 12);
    g.textAlign = 'right'; g.fillText(fmt(xmax), w - Rm, hh - B + 12);
    g.textAlign = 'left';
    drawLabel(g, L, hh - 6, spec.x.label, spec.x.sym, spec.x.unit, 11);
    drawLabel(g, 4, 13, spec.y.label, spec.y.sym, spec.y.unit, 11);
    if (spec.note) { g.font = '10px Georgia'; g.fillStyle = '#6b7782'; g.textAlign = 'right';
                     g.fillText(spec.note, w - Rm, 26); g.textAlign = 'left'; g.fillStyle = '#34495e'; }
    const cols = ['#5d6d7e', '#a9b4be', '#c8cfd6'];
    spec.curves.forEach((cv, i) => {
      g.strokeStyle = cols[Math.min(i, cols.length - 1)]; g.lineWidth = 1.6; g.beginPath();
      let on = false;
      cv.x.forEach((x, j) => {
        const y = cv.y[j];
        if (y === null) { on = false; return; }
        if (on) g.lineTo(X(x), Y(y)); else { g.moveTo(X(x), Y(y)); on = true; }
      });
      g.stroke();
    });
    const xv = v[spec.x.chan], yv = v[spec.y.chan];
    const tr = trail[spec.key];
    if (xv !== null && xv !== undefined && yv !== null && yv !== undefined) {
      const lastPt = tr[tr.length - 1];
      if (!lastPt || lastPt[0] !== xv || lastPt[1] !== yv) { tr.push([xv, yv]); if (tr.length > 90) tr.shift(); }
      tr.forEach(([a, b], i) => {
        g.fillStyle = 'rgba(192,57,43,' + (0.08 + 0.5 * i / tr.length).toFixed(2) + ')';
        g.beginPath(); g.arc(X(a), Y(b), 2.5, 0, 2 * Math.PI); g.fill();
      });
      g.fillStyle = '#c0392b'; g.strokeStyle = '#fff'; g.lineWidth = 2;
      g.beginPath(); g.arc(X(xv), Y(yv), 5, 0, 2 * Math.PI); g.fill(); g.stroke();
    }
  }
}

// ---------------------------------------------------------------------------
// 7. Start
// ---------------------------------------------------------------------------
Promise.all([fetch('/scene.json').then((r) => r.json()), fetch('/setup.json').then((r) => r.json())])
  .then(([sc, su]) => {
    S = sc; setup = su;
    if (su.yaw0_deg !== undefined) yawNow = su.yaw0_deg;
    resize();
    buildTurbine(sc);
    buildSidebar();
    const v = new URLSearchParams(location.search).get('view');   // e.g. /?view=hub
    if (v) setView(v);
    if (new URLSearchParams(location.search).get('full')) toggleFull();
    const es = new EventSource('/stream');
    es.onmessage = (e) => onFrame(JSON.parse(e.data));
    es.onerror = () => { $('status').textContent = 'lost the connection to Python (is windviz still running?)'; };
    animate();
  });
