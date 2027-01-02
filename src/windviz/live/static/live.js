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
// the one font of every canvas: Fira Sans, shipped with windviz (static/fonts; tabular digits)
const FONT = '"Fira Sans", system-ui, sans-serif';
const FONTS_READY = Promise.all(['400 16px', 'italic 400 16px', '700 16px'].map((f) => document.fonts.load(f + ' "Fira Sans"')))
  .catch(() => null);                          // a missing font falls back to the system's sans serif

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;

// Greek letters for signal symbols written in ASCII (e.g. "Omega", "psi_1", "V_tip", "C_P")
const GREEK = { Omega: 'Ω', omega: 'ω', psi: 'ψ', lambda: 'λ', beta: 'β',
                theta: 'θ', gamma: 'γ', alpha: 'α', rho: 'ρ', sigma: 'σ',
                epsilon: 'ε', tau: 'τ', phi: 'φ', Delta: 'Δ', delta: 'δ', eta: 'η' };
// units written in ASCII in the sources, shown with symbols on the page
const UNITS = { microstrain: 'με' };
const unitText = (u) => UNITS[u] || u;
function symbolParts(sym) {            // "V_tip" -> ["V", "tip"]
  if (!sym) return ['', ''];
  const i = sym.indexOf('_');
  const a = i < 0 ? sym : sym.slice(0, i), b = i < 0 ? '' : sym.slice(i + 1);
  // a Greek name anywhere in the symbol becomes its letter (e.g. "2a'Omega r" -> 2a'Ω r)
  const greek = (s) => s.replace(/[A-Za-z]+/g, (w) => GREEK[w] || w);
  return [greek(a), b ? greek(b) : ''];
}
function symbolHTML(sym) {
  const [a, b] = symbolParts(sym);
  return a ? '<i>' + a + '</i>' + (b ? '<sub>' + b + '</sub>' : '') : '';
}
// a label "name symbol [unit]" on a canvas, symbol in italics with its subscript
const FS = 1.25;                         // font scale of every chart (user, 2026-12-23: 25 % larger)
const font = (px, style = '') => (style ? style + ' ' : '') + Math.round(px * FS) + 'px ' + FONT;
function drawLabel(g, x, y, label, sym, unit, size = 12) {
  size = Math.round(size * FS);
  g.font = size + 'px ' + FONT;
  g.fillText(label + ' ', x, y); x += g.measureText(label + ' ').width;
  const [a, b] = symbolParts(sym);
  if (a) {
    g.font = 'italic ' + size + 'px ' + FONT; g.fillText(a, x, y); x += g.measureText(a).width;
    if (b) { g.font = (size - 3) + 'px ' + FONT; g.fillText(b, x, y + 3); x += g.measureText(b).width + 2; }
  }
  if (unit) { unit = unitText(unit); g.font = size + 'px ' + FONT; g.fillText(' [' + unit + ']', x, y); x += g.measureText(' [' + unit + ']').width; }
  return x;
}
function fmt(v) {
  if (v === null || v === undefined || Number.isNaN(v)) return 'n/a';
  const a = Math.abs(v);
  // at most 7 characters, so the value fits its fixed column (very large or small values go to e-notation)
  if (a >= 1e6 || (a > 0 && a < 1e-3)) return v.toExponential(1);
  return a >= 1000 ? v.toFixed(0) : a >= 100 ? v.toFixed(1) : a >= 1 ? v.toFixed(2) : a === 0 ? '0' : v.toFixed(3);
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
  g.font = 'bold 96px ' + FONT; g.textAlign = 'center'; g.textBaseline = 'middle';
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
  // one geometry per blade: they bend alike in level 05 (quasi-static) and each its own way from
  // level 07b on (vibrating: state.defl_b)
  T.bladeGeos = [bladeGeo];
  for (let k = 1; k < sc.B; k++) T.bladeGeos.push(bladeGeo.clone());
  T.bladeGeo = bladeGeo;
  const bladeMat = material(0xf7f7f2);
  for (let k = 0; k < sc.B; k++) {
    const az = new THREE.Group(); az.rotation.x = -2 * Math.PI * k / sc.B;
    const cone = new THREE.Group(); cone.rotation.y = -sc.cone_deg * DEG;
    const pitch = new THREE.Group();
    pitch.add(new THREE.Mesh(T.bladeGeos[k], bladeMat));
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
  // the turbine's height fills 1/1.2 of the view (decision 9c, 2026-12-23: a 36 % x 51 % view showing
  // the turbine as large as the earlier 60 % x 60 % one); farther back only if the view is very narrow
  const dist = 1.2 * (top - bottom) / (2 * Math.tan(camera.fov * DEG / 2)) * Math.max(1, 0.9 / camera.aspect);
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
  g.font = font(13, 'bold'); g.fillStyle = '#b03a2e'; g.textAlign = 'center'; g.textBaseline = 'middle';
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
// the view's overlays (section inset, compass, readout) grow with the view: full screen makes them
// proportionally larger, text included.  K = 1 at the default view height (about 510 px).
let K = 1;
function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  if (w < 2 || h < 2) return;
  K = Math.max(0.8, Math.min(3.0, h / 510));
  sizeInset();
  $('compass').style.width = $('compass').style.height = Math.round(96 * K) + 'px';
  $('overlay').style.fontSize = (16.2 * K).toFixed(1) + 'px';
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
// level 11 (the SCADA day): the charts run on the TIME OF DAY (seconds since midnight), not on the
// animation's clock; a jump back in time (or past midnight) starts the traces afresh
const hhmm = (s) => { const m = Math.floor(s / 60) % 1440; return String(Math.floor(m / 60)).padStart(2, '0') + ':' + String(m % 60).padStart(2, '0'); };
let lastX = -Infinity, dayView = null;
function fillDay(upto) {
  // every chart signal of the turbine shown, from midnight up to `upto` (seconds since midnight)
  const s = setup.day.series;
  if (!s) return;
  for (const k in hist) hist[k] = [];
  s.t_s.forEach((ts, i) => {
    if (ts > upto) return;
    for (const k in s) if (k !== 't_s') (hist[k] = hist[k] || []).push([ts, s[k][i]]);
  });
}
function onFrame(f) {
  last = f; lastWall = performance.now();
  const st = f.state, env = f.env || {};
  const x = st.day ? st.day.clock_h * 3600 : st.t_s;
  if (st.day && setup && setup.day) {
    // the charts always show the TURBINE SHOWN's day up to now: the whole day is computed once and
    // kept in memory (setup.day.series); the charts are refilled from it at load, for another
    // turbine and on any jump in time (back, or forward by more than 10 minutes of the day)
    if (dayView === null) { dayView = st.day.view; fillDay(x); }
    else if (st.day.view !== dayView) {            // another turbine: its day panel, ranges and series
      dayView = st.day.view;
      fetch('/setup.json').then((r) => r.json()).then((su) => {
        setup.day = su.day; setup.channels = su.channels; fillDay(lastX);
      });
    } else if (x < lastX || x - lastX > 600) fillDay(x);   // any jump (back, or forward > 10 min of the day)
  }
  lastX = x;
  for (const [k, v] of Object.entries(st.values)) {
    const e = env[k];                  // min and max since the last frame (fast cycles at high speed)
    (hist[k] = hist[k] || []).push(e ? [x, v, e[0], e[1]] : [x, v]);
    if (hist[k].length > 40000) hist[k].splice(0, 10000);
  }
  $('play').textContent = f.paused ? 'Play' : 'Pause';
  if ($('speed') !== document.activeElement && parseFloat($('speed').value) !== f.speed) $('speed').value = String(f.speed);
  const slow = f.achieved && !f.paused && f.achieved < 0.9 * f.speed;
  if (st.day) {
    // level 11: the rotor turns at its true speed and the DAY runs at the pace slider's rate, so the
    // speed drop-down gives way to a read-out of how fast the day passes (pace x 60 x real time)
    $('speed').parentElement.hidden = true;
    const x = st.day.rate * 60 * f.speed;
    const hh = Math.floor(st.day.clock_h), mm = Math.floor((st.day.clock_h % 1) * 60);
    $('status').textContent = 'day time ' + String(hh).padStart(2, '0') + ':' + String(mm).padStart(2, '0') + ' UTC  |  ' +
      (f.paused ? 'paused' : 'the day runs at ' + Math.round(x) + ' x real time (' + st.day.rate + ' min of the day per s)') +
      '  |  rotor drawn at its real speed';
  } else {
  $('speed').parentElement.hidden = false;
  $('status').textContent = 'simulated time ' + fmtTime(st.t_s) + '  |  ' +
    (f.paused ? 'paused' : 'running') + ' at ' + f.speed + ' x real time' +
    (slow ? ' (achieved ' + f.achieved.toFixed(f.achieved < 10 ? 1 : 0) + ' x: the model cannot keep up)' : '') +
    (f.speed > 1 ? '  |  rotor drawn at its real speed' : '');
  }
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

// ---------------------------------------------------------------------------
// Energy flow (as in the MATLAB views): dots from the generator down the tower and out along the
// cable, each dot's size proportional to the electrical power P / P_rated (none at P <= 0); they
// move along the path so the flow is visible.  Drawn on top of the tower (no depth test), so the
// line down the mast shows from any view.  Only sources that report power_MW have it.
// ---------------------------------------------------------------------------
const FLOW = { dots: [], path: [], length: 0, phase: 0, rmax: 1, Prated: 1 };
function buildPowerFlow(sc) {
  if (!setup.channels.power_MW) return;
  const zt = sc.tower_top_m, zg = sc.offshore ? 0.0 : sc.ground_z_m;
  const Lc = 1.2 * Math.max(sc.R_m, sc.hub_height_m);           // cable run along the ground (m)
  FLOW.path = [new THREE.Vector3(0, 0, zt), new THREE.Vector3(0, 0, zg + 0.3), new THREE.Vector3(Lc, 0, zg + 0.3)];
  FLOW.seg = [FLOW.path[0].distanceTo(FLOW.path[1]), FLOW.path[1].distanceTo(FLOW.path[2])];
  FLOW.length = FLOW.seg[0] + FLOW.seg[1];
  FLOW.rmax = 0.012 * Math.max(sc.R_m, sc.hub_height_m);         // dot radius at rated power (m)
  const ch = setup.channels.power_MW;
  FLOW.Prated = ch.ref ? ch.ref.value : (ch.max ? ch.max / 1.2 : 1.0);
  const geo = new THREE.SphereGeometry(1, 10, 8);
  FLOW.matCable = new THREE.MeshBasicMaterial({ color: 0xf1c40f });   // on the ground: normal depth test
  // opaque, no depth test or write, rendered after the tower (renderOrder 1) and before the blades
  // (renderOrder 2, set in buildTurbine): the tower never hides the dots, the blades always do
  const mat = new THREE.MeshBasicMaterial({ color: 0xf1c40f, depthTest: false, depthWrite: false });
  FLOW.matTower = mat;
  const n = Math.round(FLOW.length / (3.2 * FLOW.rmax));          // spacing of about 3 radii at rated
  for (let i = 0; i < n; i++) {
    const m = new THREE.Mesh(geo, mat); m.renderOrder = 1; m.visible = false;
    scene3.add(m); FLOW.dots.push(m);
  }
}
function updatePowerFlow(wallDt, P) {
  if (!FLOW.dots.length) return;
  const frac = Math.max(0, Math.min(1.5, (P || 0) / FLOW.Prated));
  FLOW.phase = (FLOW.phase + wallDt * 0.06) % 1;                    // the dots travel 6 % of the path per s
  const n = FLOW.dots.length;
  FLOW.dots.forEach((m, i) => {
    m.visible = frac > 0.005;
    if (!m.visible) return;
    const s = ((i / n + FLOW.phase) % 1) * FLOW.length;
    const p = s < FLOW.seg[0] ? FLOW.path[0].clone().lerp(FLOW.path[1], s / FLOW.seg[0])
                              : FLOW.path[1].clone().lerp(FLOW.path[2], (s - FLOW.seg[0]) / FLOW.seg[1]);
    m.position.copy(p);
    m.scale.setScalar(FLOW.rmax * frac);
    const onCable = s >= FLOW.seg[0];
    m.material = onCable ? FLOW.matCable : FLOW.matTower;
    m.renderOrder = onCable ? 0 : 1;
  });
}

// ---------------------------------------------------------------------------
// The blade-section inset: the section at 2/3 R seen from the tip (the blade moves to the right,
// the wind blows down the page), with the velocity triangle, the flow leaving the rotor and the
// loads per unit span -- every arrow to a FIXED scale (setup.section's design references), so
// the lengths show the magnitudes rising and falling, not only the angles.  Values come from the
// source (sources.section_state: momentum theory with the rotor's present C_T).
// ---------------------------------------------------------------------------
function arrow(g, x0, y0, x1, y1, col, wdt, label, side = 1) {
  const L = Math.hypot(x1 - x0, y1 - y0);
  if (L < 2) return;
  const ux = (x1 - x0) / L, uy = (y1 - y0) / L, hd = Math.min(10 * K, 0.35 * L);
  wdt *= K;
  g.strokeStyle = col; g.fillStyle = col; g.lineWidth = wdt;
  g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1 - ux * hd * 0.6, y1 - uy * hd * 0.6); g.stroke();
  g.beginPath(); g.moveTo(x1, y1); g.lineTo(x1 - ux * hd - uy * hd * 0.45, y1 - uy * hd + ux * hd * 0.45);
  g.lineTo(x1 - ux * hd + uy * hd * 0.45, y1 - uy * hd - ux * hd * 0.45); g.closePath(); g.fill();
  if (label) {
    g.font = font(10 * K); g.textAlign = 'center';
    const off = Math.round((14 * FS + (Math.abs(uy) > 0.7 ? 14 : 0)) * K);   // vertical arrows: label clear of the shaft
    g.fillText(label, (x0 + x1) / 2 - side * uy * off, (y0 + y1) / 2 - side * ux * off + 4);
  }
}
// The inset selector (level 05 on): 'aero' (the section at 2/3 R) or 'bend' (blade 1 as a beam).
// The choice is remembered by the browser; the bending view is offered only when the source sends
// blade loads (setup.bend), so earlier levels show the aerodynamic view alone.
let insetMode = new URLSearchParams(location.search).get('inset') || localStorage.getItem('windviz.inset') || 'aero';   // ?inset=bend also works
function sizeInset() {
  // aerodynamics: one inset at the lower right.  Bending: the blade at the LOWER LEFT (#inset2) and
  // the narrow stress and shear panels at the LOWER RIGHT (#inset), both the same height so their
  // height axes line up, clear of the turbine in the middle.  The selector sits under the right one.
  const ins = $('inset'), ins2 = $('inset2');
  const bend = !!(setup && ((insetMode === 'bend' && setup.bend) || (insetMode === 'tower' && setup.tower) || (insetMode === 'campbell' && setup.campbell)
                            || (insetMode === 'ipc' && setup.ipc) || (insetMode === 'cost' && setup.cost)
                            || (insetMode === 'day' && setup.day)));
  const costv = !!(bend && (insetMode === 'cost' || insetMode === 'day'));
  const ipcv = !!(bend && insetMode === 'ipc');
  // height: at most 330 px, and short enough to stay below the readout at the top left
  const up = 104, w = (bend && insetMode === 'campbell') ? 300 : costv ? 260 : 250, h = bend ? Math.max(220, Math.min(330, view.clientHeight / K - up - 96)) : 320;   // px at K = 1
  ins.style.width = Math.round(w * K) + 'px'; ins.style.height = Math.round(h * K) + 'px';
  ins.style.bottom = Math.round(up * K) + 'px';
  ins2.style.width = Math.round((ipcv ? 205 : costv ? 215 : 175) * K) + 'px'; ins2.style.height = Math.round(h * K) + 'px';
  // the IPC view's controls: the map's quantity under the left panel, the radius above the right one
  const q = $('ipcq'), rd = $('ipcrad');
  q.hidden = rd.hidden = !ipcv;
  q.style.bottom = Math.round((up - 26) * K) + 'px'; q.style.fontSize = (13 * K).toFixed(1) + 'px';
  rd.style.bottom = Math.round((up + h - 24) * K) + 'px';   // inside the right panel's top line rd.style.fontSize = (13 * K).toFixed(1) + 'px';
  ins2.style.bottom = Math.round(up * K) + 'px';
  if (!bend) ins2.hidden = true;
  const sel = $('insetsel');
  sel.style.right = '8px'; sel.style.bottom = Math.round((up - 26) * K) + 'px';
  sel.style.fontSize = (13 * K).toFixed(1) + 'px';
  ins.title = !bend ? 'the blade section at 2/3 R, seen from the tip: velocities and forces'
            : insetMode === 'tower' ? 'the tower: bending moment and buckling utilization along its height'
            : insetMode === 'campbell' ? 'the Campbell diagram: natural frequencies against rotor speed, the rotor orders and their crossings'
            : ipcv ? 'blade 1 through one turn: inflow angle, blade angle, angle of attack and root moment against azimuth'
            : costv ? 'your LCOE at P50 and P90, its tornado (each input +/- delta), and the running fatigue cost per MWh'
            : 'blade 1: spar-cap stress of the downwind face and shear force along the span';
  ins2.title = insetMode === 'tower' ? 'the tower and the rotor-nacelle assembly from the side, deflection exaggerated'
             : insetMode === 'campbell' ? 'each natural frequency at the current rotor speed and its distance to the nearest rotor order'
             : ipcv ? 'the rotor seen from upwind, colored by the chosen quantity; the arrow points to the 1P load center'
             : costv ? 'the turbine\'s capital cost by component (your turbine_cost)'
             : 'blade 1 pointing down, seen from the side: loads, bent shape, clearance';
}
document.querySelectorAll('#insetsel button').forEach((bt) => {
  bt.onclick = () => { insetMode = bt.dataset.inset; localStorage.setItem('windviz.inset', insetMode); sizeInset(); };
});
function drawInset() {
  // the views on offer: aerodynamics (with the section), bending (level 05), tower (level 06)
  const have = { aero: !!(setup && setup.section), bend: !!(setup && setup.bend), tower: !!(setup && setup.tower),
                 campbell: !!(setup && setup.campbell), ipc: !!(setup && setup.ipc), cost: !!(setup && setup.cost),
                 day: !!(setup && setup.day) };
  const sel = $('insetsel'), offer = Object.values(have).filter(Boolean).length >= 2;
  sel.hidden = !offer || !last;
  // the chosen view may not exist in this level (e.g. the SCADA day has no blade section): show the
  // first view that does, without changing the remembered choice
  if (!have[insetMode]) {
    const first = Object.keys(have).find((k) => have[k]);
    if (first && first !== insetMode) { insetMode = first; sizeInset(); }
  }
  const mode = have[insetMode] ? insetMode : 'aero';
  sel.querySelectorAll('button').forEach((bt) => {
    bt.hidden = !have[bt.dataset.inset];
    bt.classList.toggle('on', bt.dataset.inset === mode);
    bt.style.fontSize = 'inherit';
  });
  const two = (mode === 'bend' && last && last.state.bend) ? 'bend' : (mode === 'tower' && last && last.state.tower) ? 'tower'
            : (mode === 'campbell' && last) ? 'campbell' : (mode === 'ipc' && last && last.state.ipc) ? 'ipc'
            : (mode === 'cost' && last) ? 'cost' : (mode === 'day' && last && last.state.day) ? 'day' : '';
  if (two) {
    if ($('inset').dataset.bend !== two) { $('inset').dataset.bend = two; sizeInset(); }
    return two === 'bend' ? drawBend() : two === 'tower' ? drawTower() : two === 'ipc' ? drawIPC()
         : two === 'cost' ? drawCost() : two === 'day' ? drawDay() : drawCampbell();
  }
  if ($('inset').dataset.bend) { delete $('inset').dataset.bend; sizeInset(); }
  $('ipcq').hidden = $('ipcrad').hidden = true;
  $('inset2').hidden = true;
  const sec = setup && setup.section, cv = $('inset');
  if (!sec || !last) { cv.hidden = true; return; }
  cv.hidden = false;
  const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
  const g = cv.getContext('2d');
  g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
  const v = last.state.values, beta = last.state.pitch_deg[0];
  // level 09b: blade 1 in its OWN wind (shear, yaw crossflow, gusts): U_sec, V_t (ipc.py); before: the rotor's
  const own = !!last.state.sec_blade1;
  const a = v.a || 0, ap = v.a_t || 0, Om = (v.rpm || 0) * Math.PI / 30, r = sec.r_m;
  const U = own ? (v.U_sec || 0) : (v.U || 0), Vt = own ? (v.Vt_sec || 0) : Om * r;
  const ua = U * (1 - a), ut = Vt * (1 + ap), sw = v.swirl_sec || 0;
  const kv = 0.34 * W / sec.V_ref_m_s, kf = 0.60 * W / sec.F_ref_kN_m;   // px per m/s, px per kN/m (Fn' at the design point: 60 % of the width)
  // Section frame: dx along the blade's motion, dy downwind.  On screen the wind blows LEFT TO
  // RIGHT and the blade moves UP: screen = (ox + dy, oy - dx).
  const ox = 0.36 * W, oy = 0.46 * H;                                     // quarter chord
  const M = (dx, dy) => [ox + dy, oy - dx];
  g.fillStyle = '#34495e'; g.font = font(11 * K); g.textAlign = 'left';
  g.fillText(own ? 'blade 1 at 2/3 R, its own wind' : 'section at 2/3 R, from the tip', 6 * K, 15 * K);
  g.font = font(10 * K); g.fillStyle = '#6b7782';
  g.fillText('r = ' + r.toFixed(1) + ' m   wind \u2192   blade \u2191', 6 * K, 29 * K);
  g.fillText('values: ' + (sec.source || 'momentum, from C_T'), 6 * K, 43 * K);
  // rotor plane (vertical) and the zero-pitch chord line
  g.save(); g.setLineDash([4, 4]); g.strokeStyle = '#b8c2cc'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(ox, 50 * K); g.lineTo(ox, H - 46 * K); g.stroke();
  const cp = 0.40 * W;                                                    // chord drawn 40 % of the inset width
  const t0 = sec.twist_deg * DEG;
  const z1 = M(0.25 * cp * Math.cos(t0), -0.25 * cp * Math.sin(t0)), z2 = M(-0.75 * cp * Math.cos(t0), 0.75 * cp * Math.sin(t0));
  g.strokeStyle = '#7f8c8d';
  g.beginPath(); g.moveTo(...z1); g.lineTo(...z2); g.stroke(); g.restore();
  g.fillStyle = '#7f8c8d'; g.font = font(9 * K); g.textAlign = 'right';
  g.fillText('pitch 0', z2[0] - 4, z2[1] + 4);
  // the airfoil at twist + pitch: LE -> TE along d = (-cos th, sin th), suction side n = (sin th, cos th)
  const th = (sec.twist_deg + beta) * DEG, ddx = -Math.cos(th), ddy = Math.sin(th), nx = Math.sin(th), ny = Math.cos(th);
  g.beginPath();
  sec.x.forEach((xc, i) => {
    const u = (xc - 0.25) * cp, w = sec.y[i] * cp;
    const [px, py] = M(u * ddx + w * nx, u * ddy + w * ny);
    i ? g.lineTo(px, py) : g.moveTo(px, py);
  });
  g.closePath(); g.fillStyle = '#d5dde5'; g.fill(); g.strokeStyle = '#5d6d7e'; g.lineWidth = 1.2; g.stroke();
  // velocity triangle upstream (head to tail): rotation -Omega r (1 + a'), then the wind U (1 - a): U_rel
  const S0 = M(ut * kv, -ua * kv), S1 = M(0, -ua * kv), O = M(0, 0);
  arrow(g, ...S0, ...S1, '#27ae60', 2, own ? 'V\u209c(1+a\u2032)' : '\u03a9r(1+a\u2032)', 1);    // label left, outside the triangle
  arrow(g, ...S1, ...O, '#2471a3', 2, own ? 'U\u2099(1\u2212a)' : 'U(1\u2212a)', -1);          // label below
  arrow(g, ...S0, ...O, '#c0392b', 2.4, 'U\u1d63\u2091\u2097', -1);   // U_rel, label right
  // the flow BEHIND the blade, in the blade's frame: the same axial U (1 - a), the azimuthal part
  // grown by the wake swirl 2 a' Omega r (the reaction to the torque): Omega r (1 + 2a').  (At the
  // blade BEM uses the mean, Omega r (1 + a'); upstream it is Omega r.)  Drawn from the quarter
  // chord, downstream, to the same scale as U_rel ahead of it.
  const utb = Vt * (1 + 2 * ap), B1 = M(-utb * kv, ua * kv);
  arrow(g, ...O, ...B1, '#8e44ad', 2, '', 1);
  g.fillStyle = '#8e44ad'; g.font = font(9 * K); g.textAlign = 'left';
  g.fillText('behind: +2a\u2032' + (own ? 'V\u209c' : '\u03a9r') + ' = ' + fmt(sw) + ' m/s', Math.min(B1[0] + 6 * K, W - 150 * K), B1[1] - 2 * K);
  // loads per unit span: Fn' along the wind, Ft' along the motion
  arrow(g, ...O, ...M(0, (v.Fn_sec || 0) * kf), '#e67e22', 4, '', 1);
  arrow(g, ...O, ...M((v.Ft_sec || 0) * kf, 0), '#a04000', 4, '', 1);
  g.font = font(10 * K); g.textAlign = 'left'; g.fillStyle = '#e67e22';
  g.fillText('Fn\u2032 ' + fmt(v.Fn_sec || 0) + ' kN/m', 6 * K, H - 34 * K);
  g.fillStyle = '#a04000'; g.fillText('Ft\u2032 ' + fmt(v.Ft_sec || 0) + ' kN/m', 6 * K, H - 20 * K);
  g.fillStyle = '#34495e';
  g.fillText('\u03b1 ' + fmt(v.alpha_sec || 0) + '\u00b0  \u03c6 ' + fmt(v.phi_sec || 0) + '\u00b0  \u03b2 ' + fmt(beta) + '\u00b0', 6 * K, H - 6 * K);
  g.textAlign = 'right'; g.fillStyle = '#6b7782';
  g.fillText('U\u1d63\u2091\u2097 ' + fmt(v.W_sec || 0) + ' m/s', W - 6 * K, H - 6 * K);
}

// ---------------------------------------------------------------------------
// The blade-bending inset (level 05): blade 1 drawn pointing straight down, seen from the side (wind
// from the left, the tower to its right), at TRUE scale -- the hub, cone k and shaft tilt tau
// (together they turn the blade upwind by k + tau), the prebend (only the tip value is published:
// drawn as prebend (s/L)^2, an assumed shape), the undeflected blade dashed, the bent blade solid
// (your tip_deflection at setup.bend.fracs), your BEM's loads Fn' as arrows, the root's shear
// force and moment, and the tip-tower clearance (your tip_clearance minus the tip deflection).
// Beside it, on the same height axis: the spar-cap stress of the two faces (bending +/- E M h/(2EI)
// plus the axial stress of centrifugal force and gravity) and the shear force V(r).  Every
// scale is fixed (1.6 x the design point's largest values), so the curves grow and shrink.
// ---------------------------------------------------------------------------
function drawBend() {
  const b = setup.bend, st = last.state, p = st.bend, v = st.values;
  const prep = (cv) => {
    cv.hidden = false;
    const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
    const g = cv.getContext('2d');
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  const [g2, W2, H] = prep($('inset2')), [g, W] = prep($('inset'));
  const top = 66 * K, bot = 44 * K, pad = 6 * K;                     // the same rows in both canvases
  // geometry (m), hub at the origin, x downwind, z up.  Blade axis b and flap normal n (downwind):
  const ang = (b.cone_deg + b.tilt_deg) * DEG;
  const bx = -Math.sin(ang), bz = -Math.cos(ang), nx = Math.cos(ang), nz = -Math.sin(ang);
  const L = b.L_m, rh = b.r_hub_m;
  const pb = (sm) => b.prebend_m * (sm / L) * (sm / L);                 // prebend (upwind), assumed shape
  const P0 = (sm) => [(rh + sm) * bx - pb(sm) * nx, (rh + sm) * bz - pb(sm) * nz];   // undeflected
  const fr = [0].concat(b.fracs), dv = [0].concat(st.defl_m || b.fracs.map(() => 0));
  const delta = (sm) => {                                                // deflection at sm (m)
    const f = sm / L; let k = 1;
    while (k < fr.length - 1 && fr[k] < f) k++;
    const w = Math.max(0, Math.min(1, (f - fr[k - 1]) / (fr[k] - fr[k - 1])));
    return dv[k - 1] + w * (dv[k] - dv[k - 1]);
  };
  const P = (sm) => { const q = P0(sm), d = delta(sm); return [q[0] + d * nx, q[1] + d * nz]; };
  // the tower's diameter at height z (m from the hub)
  const tz = b.tower_z.map((z) => z - b.z_hub_m);
  const towerD = (z) => {
    if (z <= tz[0]) return b.tower_D[0];
    for (let i = 1; i < tz.length; i++) if (z <= tz[i]) return b.tower_D[i - 1] + (z - tz[i - 1]) / (tz[i] - tz[i - 1]) * (b.tower_D[i] - b.tower_D[i - 1]);
    return b.tower_D[b.tower_D.length - 1];
  };
  // true scale: one px/m both ways, as large as the left canvas allows; the right canvas uses the
  // same height map, so a station of the stress curves sits level with it on the blade
  const zmin = (rh + L) * bz - 3, zmax = 4;
  const xmin = Math.min((rh + L) * bx - b.prebend_m - 3, -6), xmax = b.overhang_m + 0.5 * Math.max(...b.tower_D) + 2;
  const k = Math.min((H - top - bot) / (zmax - zmin), (W2 - 2 * pad) / (xmax - xmin));
  const X = (x) => pad + (x - xmin) * k, Y = (z) => top + (zmax - z) * k;
  const yb = Y(zmin);                                                    // bottom of the drawing
  // ---- left canvas: the blade ----
  const lines = (gg, rows, x0) => rows.forEach(([txt, col, fs], i) => {
    gg.fillStyle = col; gg.font = font(fs * K); gg.textAlign = 'left'; gg.fillText(txt, x0, (14 + 13 * i) * K);
  });
  lines(g2, [['blade 1, pointing down', '#34495e', 10.5], ['side view, true scale, wind \u2192', '#6b7782', 8.5],
             ['cone ' + fmt(b.cone_deg) + '\u00b0 + tilt ' + fmt(b.tilt_deg) + '\u00b0', '#6b7782', 8.5],
             [b.prebend_m ? 'prebend ' + fmt(b.prebend_m) + ' m, shape assumed' : 'no prebend', '#6b7782', 8.5]], 6 * K);
  g2.strokeStyle = '#95a5a6'; g2.lineWidth = 1.2 * K; g2.fillStyle = '#ecf0f1';
  const zs = []; for (let z = Math.max(zmin, tz[0]); z <= Math.min(tz[tz.length - 1], zmax); z += 1) zs.push(z);
  if (zs.length > 1) {                                                   // the tower
    g2.beginPath();
    zs.forEach((z, i) => { const xx = X(b.overhang_m - towerD(z) / 2), yy = Y(z); i ? g2.lineTo(xx, yy) : g2.moveTo(xx, yy); });
    zs.slice().reverse().forEach((z) => g2.lineTo(X(b.overhang_m + towerD(z) / 2), Y(z)));
    g2.closePath(); g2.fill(); g2.stroke();
  }
  g2.beginPath(); g2.moveTo(X(0), Y(0)); g2.lineTo(X(b.overhang_m), Y(0)); g2.stroke();   // shaft
  g2.fillStyle = '#5d6d7e'; g2.beginPath(); g2.arc(X(0), Y(0), 3.5 * K, 0, 2 * Math.PI); g2.fill();
  const N = 40, sm = Array.from({ length: N + 1 }, (_, i) => i * L / N);
  g2.save(); g2.setLineDash([4 * K, 3 * K]); g2.strokeStyle = '#95a5a6'; g2.lineWidth = 1.2 * K;
  g2.beginPath(); sm.forEach((q, i) => { const [x, z] = P0(q); i ? g2.lineTo(X(x), Y(z)) : g2.moveTo(X(x), Y(z)); }); g2.stroke(); g2.restore();
  g2.strokeStyle = '#2c3e50'; g2.lineWidth = 3 * K;
  g2.beginPath(); g2.moveTo(X(0), Y(0)); g2.lineTo(X(rh * bx), Y(rh * bz));
  sm.forEach((q) => { const [x, z] = P(q); g2.lineTo(X(x), Y(z)); }); g2.stroke();
  const ss = b.s_sec_m, step = ss.length > 24 ? 2 : 1, kf = 0.30 * W2 / b.Fn_kN_m;   // the loads Fn'
  for (let i = 0; i < ss.length; i += step) {
    const [x, z] = P(ss[i]), Lp = p.Fn[i] * kf;
    if (Lp > 2) arrow(g2, X(x) - Lp * nx, Y(z) + Lp * nz, X(x), Y(z), '#e67e22', 1.1, '', 1);
  }
  const [rx, rz] = P(0), Vs = 0.30 * W2 * p.V[0] / b.V_kN;              // root shear force and moment
  arrow(g2, X(rx), Y(rz), X(rx) - Vs * nx, Y(rz) + Vs * nz, '#16a085', 2.2, '', 1);
  g2.strokeStyle = '#8e44ad'; g2.lineWidth = 1.8 * K;
  g2.beginPath(); g2.arc(X(rx), Y(rz), 10 * K, -0.2 * Math.PI, 0.9 * Math.PI); g2.stroke();
  const [tx, tzp] = P(L), xt = b.overhang_m - towerD(tzp) / 2, c = v.clearance;   // tip-tower clearance
  g2.strokeStyle = c < 0.3 * b.clearance0_m ? '#c0392b' : '#27ae60'; g2.lineWidth = 1.6 * K;
  g2.beginPath(); g2.moveTo(X(tx), Y(tzp)); g2.lineTo(X(xt), Y(tzp)); g2.stroke();
  g2.font = font(8.5 * K); g2.textAlign = 'left';
  g2.fillStyle = g2.strokeStyle; g2.fillText('clearance ' + fmt(c) + ' m', 6 * K, yb + 14 * K);
  g2.fillStyle = '#16a085'; g2.fillText('root V ' + fmt(p.V[0]) + ' kN', 6 * K, yb + 27 * K);
  g2.fillStyle = '#8e44ad'; g2.fillText('root M ' + fmt(v.M_root) + ' MN\u00b7m', 6 * K, yb + 40 * K);
  // ---- right canvas: the downwind cap's stress and the shear force, on the blade's height map ----
  const ys = b.s_m.map((q) => Y(P0(q)[1])), yv = ss.map((q) => Y(P0(q)[1]));
  const wsig = 0.52 * (W - 3 * pad), wv = W - 3 * pad - wsig, x1 = pad, x2 = x1 + wsig + pad;
  const panel = (x0, w, lo, hi, ticks, t1, t2) => {
    const XP = (val) => x0 + (val - lo) / (hi - lo) * w;
    g.strokeStyle = '#c8d0d8'; g.lineWidth = 1; g.strokeRect(x0, top, w, yb - top);
    g.textAlign = 'left'; g.fillStyle = '#34495e'; g.font = font(10 * K); g.fillText(t1, x0, top - 22 * K);
    g.fillStyle = '#6b7782'; g.font = font(8.5 * K); g.fillText(t2, x0, top - 8 * K);
    ticks.forEach((val, i) => {
      g.textAlign = i === 0 ? 'left' : i === ticks.length - 1 ? 'right' : 'center';
      g.fillText(fmtTick(+val.toPrecision(2)), XP(val), yb + 12 * K);
    });
    if (lo < 0 && hi > 0) { g.strokeStyle = '#95a5a6'; g.beginPath(); g.moveTo(XP(0), top); g.lineTo(XP(0), yb); g.stroke(); }
    return (val) => Math.max(x0, Math.min(x0 + w, XP(val)));          // clipped to the panel
  };
  const line = (XP, xs, yy, col) => {
    g.strokeStyle = col; g.lineWidth = 1.8 * K; g.beginPath();
    xs.forEach((val, i) => (i ? g.lineTo(XP(val), yy[i]) : g.moveTo(XP(val), yy[i])));
    g.stroke();
  };
  // downwind face: bending compression plus the (small) axial tension; the allowable -Xc/gamma_m
  const S = b.sig_MPa, XS = panel(x1, wsig, -S, 0.2 * S, [-S, 0], 'cap stress \u03c3', 'downwind face [MPa]');
  if (b.allow_c_MPa <= S) {
    g.save(); g.setLineDash([4 * K, 3 * K]); g.strokeStyle = '#2471a3'; g.lineWidth = 1 * K;
    g.beginPath(); g.moveTo(XS(-b.allow_c_MPa), top); g.lineTo(XS(-b.allow_c_MPa), yb); g.stroke(); g.restore();
  }
  line(XS, p.sig_dn, ys, '#2471a3');
  const XV = panel(x2, wv, 0, b.V_kN, [0, b.V_kN], 'shear force V', '[kN]');
  line(XV, p.V, yv, '#16a085');
  g.font = font(8.5 * K); g.textAlign = 'left'; g.fillStyle = '#6b7782';
  g.fillText('allowable \u2212' + fmt(b.allow_c_MPa) + ' MPa' + (b.allow_c_MPa > S ? ' (off scale)' : ' (dashed)'), x1, yb + 27 * K);
  g.fillText('axial force at root ' + fmt(p.N_root_kN) + ' kN', x1, yb + 40 * K);
}

// ---------------------------------------------------------------------------
// The tower inset (level 06): at the LOWER LEFT the tower and the rotor-nacelle assembly from the
// side (wind from the left), true scale except the deflection, which is drawn EXAGGERATED
// (setup.tower.exaggerate, x20: a 0.5 m sway is invisible on a 150 m tower), the undeflected
// tower dashed, the thrust T at the hub and the weights at their centers of mass; at the LOWER
// RIGHT, on the same height map, the tower's bending moment M(z) = M_fa + T (z_top - z) and the
// buckling utilization u(z) = sigma / (chi f_y / gamma_M1) with the limit 1 dashed.  Values from
// the source (sources.SupportLoads: your K, L, M functions).
// ---------------------------------------------------------------------------
function drawTower() {
  const b = setup.tower, st = last.state, p = st.tower, v = st.values;
  const prep = (cv) => {
    cv.hidden = false;
    const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
    const g = cv.getContext('2d');
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  const [g2, W2, H] = prep($('inset2')), [g, W] = prep($('inset'));
  const top = 66 * K, bot = 58 * K, pad = 6 * K, ex = b.exaggerate;
  const z = b.z_m, ztop = z[z.length - 1], zhub = b.z_hub_m || ztop + b.h_s_m;
  const zmin = 0, zmax = zhub + 0.06 * zhub;
  const xmin = Math.min(b.x_rot_m, -Math.max(...b.D_m) / 2) - 6;
  const xmax = Math.max(...b.D_m) / 2 + ex * b.w_m + 4;
  const k = Math.min((H - top - bot) / (zmax - zmin), (W2 - 2 * pad) / (xmax - xmin));
  const X = (x) => pad + (x - xmin) * k, Y = (zz) => top + (zmax - zz) * k, yb = Y(zmin);
  // ---- left canvas ----
  [['tower and nacelle, side view', '#34495e', 10.5], ['wind \u2192   heights to scale', '#6b7782', 8.5],
   ['deflection drawn \u00d7' + String(ex), '#c0392b', 8.5], ['(fore-aft, quasi-static)', '#6b7782', 8.5]].forEach(([txt, col, fs], i) => {
    g2.fillStyle = col; g2.font = font(fs * K); g2.textAlign = 'left'; g2.fillText(txt, 6 * K, (14 + 13 * i) * K);
  });
  const outline = (gg, sh) => {             // the tower's outline, its centerline moved by sh[i] (m)
    gg.beginPath();
    z.forEach((zz, i) => { const xx = X(sh[i] - b.D_m[i] / 2); i ? gg.lineTo(xx, Y(zz)) : gg.moveTo(xx, Y(zz)); });
    for (let i = z.length - 1; i >= 0; i--) gg.lineTo(X(sh[i] + b.D_m[i] / 2), Y(z[i]));
    gg.closePath();
  };
  g2.save(); g2.setLineDash([4 * K, 3 * K]); g2.strokeStyle = '#95a5a6'; g2.lineWidth = 1 * K;
  outline(g2, z.map(() => 0)); g2.stroke(); g2.restore();
  const sh = p.w.map((w) => ex * w);
  outline(g2, sh); g2.fillStyle = '#d5dde5'; g2.fill(); g2.strokeStyle = '#2c3e50'; g2.lineWidth = 1.4 * K; g2.stroke();
  // the rotor-nacelle assembly on the bent top: tilted with the top's slope (exaggerated alike)
  const n = z.length, slope = (sh[n - 1] - sh[n - 2]) / (z[n - 1] - z[n - 2]);
  const R = (x, zz) => [X(sh[n - 1] + x + slope * (zz - ztop)), Y(zz - slope * x)];   // small-angle turn about the top
  const nac = [[b.x_rot_m, ztop + 0.3 * b.h_s_m], [Math.max(b.x_nac_m, 0) + 0.5 * b.D_m[n - 1] + 3, ztop + 0.3 * b.h_s_m],
               [Math.max(b.x_nac_m, 0) + 0.5 * b.D_m[n - 1] + 3, ztop + 1.7 * b.h_s_m], [b.x_rot_m, ztop + 1.7 * b.h_s_m]];
  g2.beginPath(); nac.forEach(([x, zz], i) => { const [px, py] = R(x, zz); i ? g2.lineTo(px, py) : g2.moveTo(px, py); });
  g2.closePath(); g2.fillStyle = '#aab7c4'; g2.fill(); g2.strokeStyle = '#2c3e50'; g2.stroke();
  const [hx, hy] = R(b.x_rot_m, ztop + b.h_s_m);
  g2.strokeStyle = '#2c3e50'; g2.lineWidth = 2.2 * K;                       // the rotor's stub (edge-on)
  g2.beginPath(); g2.moveTo(hx, hy - 0.05 * zhub * k); g2.lineTo(hx, hy + 0.05 * zhub * k); g2.stroke();
  const Tl = 0.32 * W2 * (v.thrust_kN || 0) / (setup.channels.thrust_kN.max || 1);
  arrow(g2, hx - Tl, hy, hx, hy, '#e67e22', 2.2, '', 1);                  // thrust onto the rotor
  g2.font = font(8.5 * K); g2.textAlign = 'left';
  g2.fillStyle = '#e67e22'; g2.fillText('thrust T ' + fmt(v.thrust_kN || 0) + ' kN', 6 * K, yb + 14 * K);
  g2.fillStyle = '#34495e'; g2.fillText('top deflection ' + fmt(v.tower_defl) + ' m', 6 * K, yb + 27 * K);
  g2.fillText('base moment ' + fmt(v.M_base) + ' MN\u00b7m', 6 * K, yb + 40 * K);
  const f = b.f_tower_Hz;
  g2.fillStyle = '#6b7782'; g2.fillText('f\u2081 ' + fmt(f[0]) + ' Hz (your M), ' + fmt(b.f1_rayleigh_Hz) + ' (L)', 6 * K, yb + 53 * K);
  // ---- right canvas: M(z) and the utilization on the same height map ----
  const wm = 0.52 * (W - 3 * pad), wu = W - 3 * pad - wm, x1 = pad, x2 = x1 + wm + pad;
  const yz = z.map((zz) => Y(zz));
  const panel = (x0, w, lo, hi, ticks, t1, t2) => {
    const XP = (val) => x0 + (val - lo) / (hi - lo) * w;
    g.strokeStyle = '#c8d0d8'; g.lineWidth = 1; g.strokeRect(x0, top, w, yb - top);
    g.textAlign = 'left'; g.fillStyle = '#34495e'; g.font = font(10 * K); g.fillText(t1, x0, top - 22 * K);
    g.fillStyle = '#6b7782'; g.font = font(8.5 * K); g.fillText(t2, x0, top - 8 * K);
    ticks.forEach((val, i) => {
      g.textAlign = i === 0 ? 'left' : i === ticks.length - 1 ? 'right' : 'center';
      g.fillText(fmtTick(+val.toPrecision(2)), XP(val), yb + 12 * K);
    });
    if (lo < 0 && hi > 0) { g.strokeStyle = '#95a5a6'; g.beginPath(); g.moveTo(XP(0), top); g.lineTo(XP(0), yb); g.stroke(); }
    return (val) => Math.max(x0, Math.min(x0 + w, XP(val)));
  };
  const line = (XP, xs, col) => {
    g.strokeStyle = col; g.lineWidth = 1.8 * K; g.beginPath();
    xs.forEach((val, i) => (i ? g.lineTo(XP(val), yz[i]) : g.moveTo(XP(val), yz[i])));
    g.stroke();
  };
  const Ms = b.M_MNm, XM = panel(x1, wm, -0.3 * Ms, Ms, [-0.3 * Ms, 0, Ms], 'bending moment', 'M(z) [MN\u00b7m]');
  line(XM, p.M, '#8e44ad');
  const XU = panel(x2, wu, 0, 1.2, [0, 1, 1.2], 'buckling', 'utilization u');
  g.save(); g.setLineDash([4 * K, 3 * K]); g.strokeStyle = '#c0392b'; g.lineWidth = 1 * K;
  g.beginPath(); g.moveTo(XU(1), top); g.lineTo(XU(1), yb); g.stroke(); g.restore();
  line(XU, p.util, '#c0392b');
  g.font = font(8.5 * K); g.textAlign = 'left'; g.fillStyle = '#6b7782';
  g.fillText('u = \u03c3 / (\u03c7 f_y / \u03b3_M1), your shell_buckling', x1, yb + 27 * K);
  g.fillText('largest ' + fmt(v.util) + ' (limit 1)', x1, yb + 40 * K);
  g.fillText('steps: wall thickness changes can by can', x1, yb + 53 * K);
}

// ---------------------------------------------------------------------------
// The Campbell diagram (level 07): every natural frequency your O and P functions give (setup.campbell,
// computed once at start-up) against the rotor speed n, with the rotor orders hP (f = h n / 60: 1P
// from an imbalance, 3P, 6P, 9P from each blade passing the tower or sweeping through sheared
// wind), the operating speed range shaded, the crossings your nP_crossings found inside it, the
// whirl of the rotor on its mount (your coleman, seen from the nacelle) as dots, and a line at the
// current rotor speed that moves as the turbine runs.  Left canvas: each frequency at the current
// speed and its distance to the nearest rotor order, (f - h n/60) / (h n/60), and the soft-stiff
// verdict of your soft_stiff_window.
// ---------------------------------------------------------------------------
const CAMPBELL_STYLE = {
  tower: ['#2c3e50', []], tower2: ['#2c3e50', [5, 3]], flap: ['#2471a3', []], flap2: ['#2471a3', [5, 3]], edge: ['#27ae60', []],
};
// ---------------------------------------------------------------------------
// The IPC inset (level 09b; ipc.py's state.ipc, every controller interval).  LEFT: the rotor seen
// from upwind (psi = 0 up, the blades turning clockwise), each blade painting its sector with the
// chosen quantity as it passes -- local wind U_n, angle of attack alpha, load Fn' (each as its
// departure from the mean around its ring: the 1P pattern, not the radial growth) or the pitch
// offset -- and an arrow from the hub to the 1P load center psi_c = atan2(M_yaw, M_tilt) (your
// coleman), its length |(M_tilt, M_yaw)|.  RIGHT: blade 1 through one turn at the slider's radius:
// inflow angle phi, blade angle theta + beta and alpha = phi - (theta + beta) against blade 1's
// azimuth, and the root moment M_1 below (from zero); the present turn bold, two before it faded.
// The page keeps the history itself (restarted when the simulation's time goes back).
// ---------------------------------------------------------------------------
const IPC_NA = 72;                                       // azimuth bins of the rotor map (5 deg each)
const IPC_Q = {                                          // the map's quantities: label, departure?, range
  Un: { label: 'local wind U\u2099: departure from its ring mean', unit: '%', rel: true, span: 40 },
  alpha: { label: 'angle of attack \u03b1: departure from its ring mean', unit: '\u00b0', rel: false, span: 4 },
  Fn: { label: 'load Fn\u2032: departure from its ring mean', unit: '%', rel: true, span: 60 },
  db: { label: 'pitch offset \u0394\u03b2 (your ipc_step)', unit: '\u00b0', rel: null, span: 4 },
};
let ipcQ = localStorage.getItem('windviz.ipcq') || 'Fn';
let ipcR = +(localStorage.getItem('windviz.ipcr') || 0.67);
const ipcH = { t: -1, u: null, samples: [], maps: null, prev: [null, null, null] };
document.querySelectorAll('#ipcq button').forEach((bt) => {
  bt.onclick = () => { ipcQ = bt.dataset.q; localStorage.setItem('windviz.ipcq', ipcQ); };
});
$('ipcr').value = ipcR; $('ipcrv').textContent = ipcR.toFixed(2);
$('ipcr').oninput = () => { ipcR = +$('ipcr').value; $('ipcrv').textContent = ipcR.toFixed(2); localStorage.setItem('windviz.ipcr', ipcR); };
function ipcReset(ns) {
  ipcH.u = null; ipcH.samples = []; ipcH.prev = [null, null, null];
  ipcH.maps = {}; for (const q of Object.keys(IPC_Q)) ipcH.maps[q] = new Float32Array(IPC_NA * ns).fill(NaN);
}
function ipcTake(d, ns) {
  // a new sample (once per controller interval): the history of blade 1 and the rotor map
  if (!ipcH.maps || d.t < ipcH.t) ipcReset(ns);
  if (d.t === ipcH.t) return;
  ipcH.t = d.t;
  ipcH.u = ipcH.u === null ? d.psi1 : ipcH.u + ((((d.psi1 - ipcH.u) % 360) + 540) % 360 - 180);   // unwrapped (deg)
  ipcH.samples.push({ u: ipcH.u, psi: d.psi1, phi: d.phi, thb: d.thb, alpha: d.alpha[0], M: d.M[0] });
  while (ipcH.samples.length && ipcH.samples[0].u < ipcH.u - 3 * 360) ipcH.samples.shift();
  for (let k = 0; k < 3; k++) {                          // the page's blade k sits at psi_1 - 120 k deg
    const psi = ((d.psi1 - 120 * k) % 360 + 360) % 360, p0 = ipcH.prev[k];
    let from = psi, dpsi = 0;
    if (p0 !== null) { dpsi = ((psi - p0) % 360 + 360) % 360; if (dpsi < 120) from = p0; else dpsi = 0; }
    const n = Math.max(1, Math.ceil(dpsi / (360 / IPC_NA)));
    for (let j = 0; j < n; j++) {                        // paint every bin swept since the last sample
      const a = Math.floor((((from + dpsi * (j + 1) / n) % 360) / 360) * IPC_NA) % IPC_NA;
      for (let s = 0; s < ns; s++) {
        ipcH.maps.Un[a * ns + s] = d.Un[k][s]; ipcH.maps.alpha[a * ns + s] = d.alpha[k][s];
        ipcH.maps.Fn[a * ns + s] = d.Fn[k][s]; ipcH.maps.db[a * ns + s] = d.db[k];
      }
    }
    ipcH.prev[k] = psi;
  }
}
function divColor(x) {                                   // x in [-1, 1]: blue - light gray - red
  x = Math.max(-1, Math.min(1, x || 0));
  const c0 = [240, 240, 240], c1 = x < 0 ? [33, 102, 172] : [178, 24, 43], f = Math.abs(x);
  return 'rgb(' + c0.map((c, i) => Math.round(c + (c1[i] - c) * f)).join(',') + ')';
}
function drawIPC() {
  const d = last.state.ipc, S = setup.ipc, rR = S.rR, ns = rR.length;
  ipcTake(d, ns);
  const prep = (cv) => {
    cv.hidden = false;
    const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
    const g = cv.getContext('2d');
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  $('ipcq').querySelectorAll('button').forEach((bt) => bt.classList.toggle('on', bt.dataset.q === ipcQ));
  // ---- LEFT: the rotor from upwind
  const [g2, W2, H2] = prep($('inset2'));
  const Q = IPC_Q[ipcQ], map = ipcH.maps[ipcQ];
  g2.fillStyle = '#34495e'; g2.font = font(11 * K); g2.textAlign = 'left';
  g2.fillText('rotor from upwind, IPC ' + (d.on ? 'on' : 'off'), 6 * K, 15 * K);
  const Rd = Math.min(W2 / 2 - 12 * K, (H2 - 112 * K) / 2), cx = W2 / 2, cy = 26 * K + Rd;
  const edge = rR.map((x, s) => s === 0 ? x - (rR[1] - x) / 2 : (rR[s - 1] + x) / 2).concat([rR[ns - 1] + (rR[ns - 1] - rR[ns - 2]) / 2]);
  // each ring's mean (for the departures), over the bins painted so far
  const mean = new Array(ns).fill(0);
  for (let s = 0; s < ns; s++) {
    let sum = 0, n = 0;
    for (let a = 0; a < IPC_NA; a++) { const x = map[a * ns + s]; if (!isNaN(x)) { sum += x; n++; } }
    mean[s] = n ? sum / n : NaN;
  }
  const da = 2 * Math.PI / IPC_NA;
  for (let a = 0; a < IPC_NA; a++) {
    const t0 = a * da - Math.PI / 2, t1 = t0 + da * 1.04;          // canvas angle of psi: psi - 90 deg
    for (let s = 0; s < ns; s++) {
      const x = map[a * ns + s];
      if (isNaN(x)) continue;
      const dep = Q.rel === true ? 100 * (x / mean[s] - 1) : Q.rel === false ? x - mean[s] : x;
      const span = ipcQ === 'db' ? S.dbmax_deg : Q.span;
      g2.fillStyle = divColor(dep / span);
      g2.beginPath(); g2.arc(cx, cy, edge[s + 1] * Rd, t0, t1); g2.arc(cx, cy, edge[s] * Rd, t1, t0, true); g2.closePath(); g2.fill();
    }
  }
  g2.strokeStyle = '#b8c2cc'; g2.lineWidth = 1;
  g2.beginPath(); g2.arc(cx, cy, edge[ns] * Rd, 0, 2 * Math.PI); g2.stroke();
  // the blades (blade 1 thicker, labeled) and the 1P load center
  for (let k = 0; k < 3; k++) {
    const p = (d.psi1 - 120 * k) * DEG;
    g2.strokeStyle = '#2c3e50'; g2.lineWidth = (k === 0 ? 3 : 1.5) * K;
    g2.beginPath(); g2.moveTo(cx + edge[0] * Rd * Math.sin(p), cy - edge[0] * Rd * Math.cos(p));
    g2.lineTo(cx + Rd * Math.sin(p), cy - Rd * Math.cos(p)); g2.stroke();
    if (k === 0) { g2.fillStyle = '#2c3e50'; g2.font = font(10 * K); g2.textAlign = 'center';
                   g2.fillText('1', cx + (Rd + 8 * K) * Math.sin(p), cy - (Rd + 8 * K) * Math.cos(p) + 4 * K); }
  }
  const mag = Math.hypot(d.tilt, d.yaw), pc = Math.atan2(d.yaw, d.tilt), Lc = Math.min(1, mag / (0.4 * S.M0_MNm)) * Rd;
  arrow(g2, cx, cy, cx + Lc * Math.sin(pc), cy - Lc * Math.cos(pc), '#000', 3, '', 1);
  g2.fillStyle = '#2c3e50'; g2.beginPath(); g2.arc(cx, cy, 3 * K, 0, 2 * Math.PI); g2.fill();
  // the color bar and the readouts
  const by = cy + Rd + 14 * K, bx0 = 22 * K, bx1 = W2 - 22 * K;
  for (let i = 0; i < 60; i++) { g2.fillStyle = divColor(-1 + 2 * (i + 0.5) / 60); g2.fillRect(bx0 + (bx1 - bx0) * i / 60, by, (bx1 - bx0) / 60 + 1, 8 * K); }
  const span = ipcQ === 'db' ? S.dbmax_deg : Q.span;
  g2.fillStyle = '#34495e'; g2.font = font(9 * K); g2.textAlign = 'center';
  [-1, 0, 1].forEach((f) => g2.fillText((f > 0 ? '+' : f < 0 ? '\u2212' : '') + Math.round(Math.abs(f * span)) + Q.unit, bx0 + (bx1 - bx0) * (f + 1) / 2, by + 20 * K));
  g2.textAlign = 'left'; g2.font = font(9 * K);
  g2.fillText(Q.label, 6 * K, by + 34 * K);
  g2.fillText('arrow: 1P load center (coleman)', 6 * K, by + 48 * K);
  g2.fillText('|(M_tilt, M_yaw)| = ' + fmt(mag) + ' MN\u00b7m', 6 * K, by + 61 * K);
  // ---- RIGHT: blade 1 through one turn at the slider's radius
  const [g, W, H] = prep($('inset'));
  const si = Math.max(0, Math.min(ns - 1.001, (ipcR - rR[0]) / (rR[ns - 1] - rR[0]) * (ns - 1)));
  const i0 = Math.floor(si), fr = si - i0, at = (arr) => arr[i0] + fr * (arr[i0 + 1] - arr[i0]);
  const sm = ipcH.samples.map((x) => ({ u: x.u, psi: x.psi, phi: at(x.phi), thb: at(x.thb), al: at(x.alpha), M: x.M }));
  g.fillStyle = '#34495e'; g.font = font(11 * K); g.textAlign = 'left';
  g.fillText('blade 1', 6 * K, 15 * K);                // the r/R slider shares this line
  const L = 40 * K, Rr = W - 14 * K, ya0 = 46 * K, ya1 = 0.56 * H, ym0 = 0.66 * H, ym1 = H - 30 * K;
  const X = (p) => L + (Rr - L) * p / 360;
  let lo = Infinity, hi = -Infinity, mh = 0;
  sm.forEach((x) => { lo = Math.min(lo, x.phi, x.thb, x.al); hi = Math.max(hi, x.phi, x.thb, x.al); mh = Math.max(mh, x.M); });
  if (!isFinite(lo)) { lo = 0; hi = 10; }
  lo = 2 * Math.floor((lo - 1) / 2); hi = 2 * Math.ceil((hi + 1) / 2);
  if (hi - lo < 8) { const c = (hi + lo) / 2; lo = c - 4; hi = c + 4; }
  const mStep = niceStep(Math.max(mh, 1e-3) * 1.15 / 3), mTop = mStep * Math.ceil(Math.max(mh, 1e-3) * 1.15 / mStep);
  const YA = (y) => ya1 - (ya1 - ya0) * (y - lo) / (hi - lo), YM = (y) => ym1 - (ym1 - ym0) * y / mTop;
  // axes and ticks
  g.strokeStyle = '#d0d7de'; g.lineWidth = 1; g.font = font(9 * K); g.fillStyle = '#4a5560';
  [0, 90, 180, 270, 360].forEach((p) => { g.beginPath(); g.moveTo(X(p), ya0); g.lineTo(X(p), ym1); g.stroke(); });
  g.textAlign = 'center';
  [[0, '0 up'], [90, '90'], [180, '180 down'], [270, '270'], [360, '360']].forEach(([p, s]) => g.fillText(s, X(p), ym1 + 12 * K));
  g.fillText('azimuth of blade 1 \u03c8 [deg]', (L + Rr) / 2, ym1 + 25 * K);
  g.textAlign = 'right';
  const aStep = niceStep((hi - lo) / 3);
  for (let y = Math.ceil(lo / aStep) * aStep; y <= hi + 1e-9; y += aStep) { g.fillText(fmtTick(y), L - 3 * K, YA(y) + 3 * K); g.beginPath(); g.moveTo(L, YA(y)); g.lineTo(Rr, YA(y)); g.stroke(); }
  for (let y = 0; y <= mTop + 1e-9; y += mStep) { g.fillText(fmtTick(y), L - 3 * K, YM(y) + 3 * K); g.beginPath(); g.moveTo(L, YM(y)); g.lineTo(Rr, YM(y)); g.stroke(); }
  g.save(); g.translate(10 * K, (ya0 + ya1) / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.fillText('angle [deg]', 0, 0); g.restore();
  g.save(); g.translate(10 * K, (ym0 + ym1) / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.fillText('M\u2081 [MN\u00b7m]', 0, 0); g.restore();
  // the curves: this turn bold, the two before it faded; a break where the azimuth wraps
  const cur = sm.length ? Math.floor(sm[sm.length - 1].u / 360) : 0;
  const curves = [['phi', '#2471a3', YA], ['thb', '#34495e', YA], ['al', '#c0392b', YA], ['M', '#e67e22', YM]];
  for (const [key, col, Y] of curves) {
    for (let back = 2; back >= 0; back--) {
      g.strokeStyle = col; g.globalAlpha = back === 0 ? 1 : back === 1 ? 0.4 : 0.18; g.lineWidth = (back === 0 ? 2 : 1.5) * K;
      g.beginPath(); let pen = false, pp = null;
      for (const x of sm) {
        if (Math.floor(x.u / 360) !== cur - back) { pen = false; continue; }
        if (pp !== null && x.psi < pp) pen = false;
        pen ? g.lineTo(X(x.psi), Y(x[key])) : g.moveTo(X(x.psi), Y(x[key]));
        pen = true; pp = x.psi;
      }
      g.stroke();
    }
    g.globalAlpha = 1;
    if (sm.length) { const x = sm[sm.length - 1]; g.fillStyle = col; g.beginPath(); g.arc(X(x.psi), Y(x[key]), 3.5 * K, 0, 2 * Math.PI); g.fill(); }
  }
  // the legend: colored swatches, text in the text color
  g.font = font(9 * K); g.textAlign = 'left';
  [['#2471a3', 'inflow \u03c6'], ['#34495e', 'blade \u03b8+\u03b2'], ['#c0392b', '\u03b1 = \u03c6\u2212(\u03b8+\u03b2)']].forEach(([c, s], i) => {
    const x0 = 6 * K + i * (W - 6 * K) / 3;
    g.strokeStyle = c; g.lineWidth = 2 * K; g.beginPath(); g.moveTo(x0, 33 * K); g.lineTo(x0 + 10 * K, 33 * K); g.stroke();
    g.fillStyle = '#34495e'; g.fillText(s, x0 + 12 * K, 36 * K);
  });
  g.fillText('root moment M\u2081', L + 4 * K, ym0 - 4 * K);
}

// ---------------------------------------------------------------------------
// The cost inset (level 10b; setup.cost, priced once at start-up by your module-AA functions).
// LEFT: the turbine's capital cost by component (your turbine_cost), the largest ten as bars and the
// rest as "others", each labeled in M USD with its share.  RIGHT: your LCOE at P50 and P90 (your
// uncertainty: P90 energy = P50 (1 - 1.282 sigma)), the tornado of LCOE with CapEx, FCR, OpEx and
// energy each changed by +/- delta, and the running numbers: energy made and its worth, the tower's
// fatigue cost per MWh (tower cost x design life used / energy) against "as designed" (the tower's
// cost spread over its design-life energy) and the undamped twin's.  Axes from zero for the costs.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// The day inset (level 11; setup.day fixed, state.day each step).  LEFT: the farm map -- each turbine
// a disk sized and colored by its measured power now (hollow: waked, your free_stream says not free;
// gray: not logged), the turbine shown ringed, the wind arrow (from theta_w) and north.  RIGHT, top:
// the whole day's power of the turbine shown, your steady model (line) and the SCADA (dots), a cursor
// at the time now; bottom: the month's measured power curve (your bin_curve, dots), your schedule's
// power curve (line), and now the model (filled) and the measurement (open) at the wind now.
// Axes from zero (power is a magnitude).
// ---------------------------------------------------------------------------
function drawDay() {
  const c = setup.day, s = last.state.day;
  const prep = (cv) => {
    cv.hidden = false;
    const q = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * q) || cv.height !== Math.round(H * q)) { cv.width = Math.round(W * q); cv.height = Math.round(H * q); }
    const g = cv.getContext('2d');
    g.setTransform(q, 0, 0, q, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  const [g2, W2, H2] = prep($('inset2')), [g, W, H] = prep($('inset'));
  // LEFT: the farm map (east right, north up)
  const xs = c.x_m, ys = c.y_m, n = xs.length;
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const span = Math.max(x1 - x0, y1 - y0, 1), T = 44 * K, Bm = 66 * K, M = 14 * K;
  const sc = Math.min((W2 - 2 * M) / span, (H2 - T - Bm) / span);
  const cx = W2 / 2, cy = T + (H2 - T - Bm) / 2;
  const X = (x) => cx + (x - (x0 + x1) / 2) * sc, Y = (y) => cy - (y - (y0 + y1) / 2) * sc;
  g2.fillStyle = '#34495e'; g2.font = font(11 * K); g2.textAlign = 'left';
  g2.fillText(c.farm + ', ' + c.date, 6 * K, 15 * K);
  g2.font = font(9 * K); g2.fillStyle = '#6b7782';
  g2.fillText(String(Math.floor(s.clock_h)).padStart(2, '0') + ':' + String(Math.floor((s.clock_h % 1) * 60)).padStart(2, '0')
              + ' UTC', 6 * K, 28 * K);
  // the legend: fill = free stream or waked (your free_stream); color and size = measured power now
  const pcol = (f) => 'rgb(' + Math.round(30 + 190 * f) + ',' + Math.round(110 - 40 * f) + ',' + Math.round(180 - 150 * f) + ')';
  let ly = H2 - 50 * K;
  g2.font = font(8.5 * K); g2.textAlign = 'left'; g2.fillStyle = '#34495e';
  g2.beginPath(); g2.arc(12 * K, ly, 5 * K, 0, 2 * Math.PI); g2.fillStyle = pcol(0.7); g2.fill();
  g2.fillStyle = '#34495e'; g2.fillText('free stream', 21 * K, ly + 3 * K);
  g2.beginPath(); g2.arc(86 * K, ly, 5 * K, 0, 2 * Math.PI); g2.strokeStyle = pcol(0.7); g2.lineWidth = 2 * K; g2.stroke();
  g2.fillText('waked', 95 * K, ly + 3 * K);
  g2.beginPath(); g2.arc(140 * K, ly, 5 * K, 0, 2 * Math.PI); g2.fillStyle = pcol(0.7); g2.fill();
  g2.beginPath(); g2.arc(140 * K, ly, 8 * K, 0, 2 * Math.PI); g2.strokeStyle = '#2c3e50'; g2.lineWidth = 1.5 * K; g2.stroke();
  g2.fillStyle = '#34495e'; g2.fillText('shown', 151 * K, ly + 3 * K);
  ly += 16 * K;
  g2.fillStyle = '#34495e'; g2.fillText('color and size: measured power now', 6 * K, ly);
  ly += 9 * K;
  const bx0 = 12 * K, bx1 = W2 - 12 * K;                 // the power color bar (the disk's size grows with it too)
  for (let i = 0; i <= 40; i++) { const f = i / 40; g2.fillStyle = pcol(f); g2.fillRect(bx0 + f * (bx1 - bx0), ly - 4 * K, (bx1 - bx0) / 40 + 1, 7 * K); }
  g2.fillStyle = '#34495e'; g2.textAlign = 'left';
  g2.fillText('0 MW', bx0, ly + 13 * K);
  g2.textAlign = 'right'; g2.fillText((c.rated_kW / 1000).toFixed(2) + ' MW (rated)', bx1, ly + 13 * K); g2.textAlign = 'left';
  const rmax = Math.max(4 * K, Math.min(0.35 * c.D_m * 4 * sc, 12 * K));
  for (let i = 0; i < n; i++) {
    const P = s.P_kW[i], f = P === null ? 0 : Math.max(0, Math.min(1, P / c.rated_kW));
    const r = rmax * (0.35 + 0.65 * Math.sqrt(f));
    g2.beginPath(); g2.arc(X(xs[i]), Y(ys[i]), r, 0, 2 * Math.PI);
    if (P === null) { g2.strokeStyle = '#b8c2cc'; g2.lineWidth = 1; g2.stroke(); continue; }
    const col = 'rgb(' + Math.round(30 + 190 * f) + ',' + Math.round(110 - 40 * f) + ',' + Math.round(180 - 150 * f) + ')';
    if (s.free[i]) { g2.fillStyle = col; g2.fill(); } else { g2.strokeStyle = col; g2.lineWidth = 2 * K; g2.stroke(); }
    if (i === s.view) { g2.beginPath(); g2.arc(X(xs[i]), Y(ys[i]), r + 4 * K, 0, 2 * Math.PI); g2.strokeStyle = '#2c3e50'; g2.lineWidth = 1.5 * K; g2.stroke(); }
  }
  // the turbine numbers (the farm's own: Penmanshiel has no 3), beside each disk
  g2.font = font(8 * K); g2.fillStyle = '#34495e'; g2.textAlign = 'left';
  for (let i = 0; i < n; i++) {
    const lab = String((c.names || [])[i] ?? i + 1), wl = g2.measureText(lab).width;
    const right = X(xs[i]) + rmax + 2 * K + wl <= W2 - 3 * K;          // left of the disk if it would not fit
    g2.textAlign = right ? 'left' : 'right';
    g2.fillText(lab, X(xs[i]) + (right ? 1 : -1) * (rmax + 2 * K), Y(ys[i]) - rmax + 4 * K);
  }
  g2.textAlign = 'left';
  // the wind arrow: blowing FROM theta_w (so it points toward theta_w + 180), at the upper right
  const ax = W2 - 26 * K, ay = T + 16 * K, L = 16 * K, th = (s.wd + 180) * Math.PI / 180;
  const dx = Math.sin(th) * L, dy = -Math.cos(th) * L;
  g2.strokeStyle = '#2471a3'; g2.lineWidth = 2 * K; g2.beginPath(); g2.moveTo(ax - dx, ay - dy); g2.lineTo(ax + dx, ay + dy); g2.stroke();
  const hd = Math.atan2(dy, dx);
  g2.beginPath(); g2.moveTo(ax + dx, ay + dy);
  g2.lineTo(ax + dx - 6 * K * Math.cos(hd - 0.5), ay + dy - 6 * K * Math.sin(hd - 0.5));
  g2.lineTo(ax + dx - 6 * K * Math.cos(hd + 0.5), ay + dy - 6 * K * Math.sin(hd + 0.5)); g2.closePath(); g2.fillStyle = '#2471a3'; g2.fill();
  g2.font = font(8.5 * K); g2.textAlign = 'center'; g2.fillStyle = '#2471a3';
  g2.textAlign = 'right'; g2.fillText(s.U.toFixed(1) + ' m/s', ax - L - 4 * K, ay + 3 * K); g2.textAlign = 'center';
  g2.fillStyle = '#6b7782'; g2.fillText('N', 14 * K, T + 4 * K);
  g2.beginPath(); g2.moveTo(14 * K, T + 8 * K); g2.lineTo(14 * K, T + 22 * K); g2.strokeStyle = '#6b7782'; g2.lineWidth = 1; g2.stroke();
  // RIGHT, top: the day's power of the turbine shown
  const Pr = c.rated_kW * 1.15, L1 = 40 * K, R1 = W - 8 * K, T1 = 22 * K, B1 = H * 0.42;
  const Xt = (h) => L1 + h / 24 * (R1 - L1), Yp = (P) => B1 - Math.max(0, Math.min(P, Pr)) / Pr * (B1 - T1);
  g.fillStyle = '#34495e'; g.font = font(10 * K); g.textAlign = 'left';
  g.fillText('turbine ' + ((c.names || [])[s.view] ?? s.view + 1) + ': your model (line), SCADA (dots)', 6 * K, 13 * K);
  g.strokeStyle = '#95a5a6'; g.lineWidth = 1; g.strokeRect(L1, T1, R1 - L1, B1 - T1);
  g.font = font(8.5 * K); g.fillStyle = '#6b7782'; g.textAlign = 'right';
  for (let P = 0; P <= c.rated_kW + 1; P += c.rated_kW / 2) g.fillText((P / 1000).toFixed(P ? 1 : 0), L1 - 3 * K, Yp(P) + 3 * K);
  g.textAlign = 'center';
  for (let h = 0; h <= 24; h += 6) g.fillText(h + ' h', Xt(h), B1 + 11 * K);
  g.save(); g.translate(11 * K, (T1 + B1) / 2); g.rotate(-Math.PI / 2); g.fillText('P [MW]', 0, 0); g.restore();
  const dm = c.day;
  g.strokeStyle = '#c0392b'; g.lineWidth = 1.4 * K; g.beginPath();
  dm.t_h.forEach((h, i) => { const y = Yp(dm.P_model_kW[i]); if (i) g.lineTo(Xt(h), y); else g.moveTo(Xt(h), y); });
  g.stroke();
  g.fillStyle = '#2471a3';
  dm.t_h.forEach((h, i) => { const m = dm.P_meas_kW[i]; if (m !== null && isFinite(m)) { g.beginPath(); g.arc(Xt(h), Yp(m), 1.6 * K, 0, 2 * Math.PI); g.fill(); } });
  g.strokeStyle = '#2c3e50'; g.lineWidth = 1; g.beginPath(); g.moveTo(Xt(s.clock_h), T1); g.lineTo(Xt(s.clock_h), B1); g.stroke();
  // RIGHT, bottom: the power curve
  const T2 = B1 + 42 * K, B2 = H - 26 * K, Umax = 25;
  const Xu = (u) => L1 + Math.min(u, Umax) / Umax * (R1 - L1), Yq = (P) => B2 - Math.max(0, Math.min(P, Pr)) / Pr * (B2 - T2);
  g.fillStyle = '#34495e'; g.font = font(10 * K); g.textAlign = 'left';
  g.fillText('power curve', 6 * K, T2 - 22 * K);
  {                                                       // its legend: the symbols and what they are
    let lx = 10 * K; const ly = T2 - 8 * K;
    g.font = font(8 * K);
    g.fillStyle = '#c0392b'; g.beginPath(); g.arc(lx, ly, 3.5 * K, 0, 2 * Math.PI); g.fill();
    g.fillStyle = '#34495e'; g.fillText('your model now', lx + 6 * K, ly + 3 * K); lx += 14 * K + g.measureText('your model now').width;
    g.strokeStyle = '#2471a3'; g.lineWidth = 2 * K; g.beginPath(); g.arc(lx, ly, 4 * K, 0, 2 * Math.PI); g.stroke();
    g.fillText('SCADA now', lx + 7 * K, ly + 3 * K); lx += 16 * K + g.measureText('SCADA now').width;
    g.fillStyle = '#9aa5b1'; g.beginPath(); g.arc(lx, ly, 2 * K, 0, 2 * Math.PI); g.fill();
    g.fillStyle = '#34495e'; g.fillText('month, whole farm', lx + 5 * K, ly + 3 * K);
    g.font = font(8.5 * K);
  }
  g.strokeStyle = '#95a5a6'; g.strokeRect(L1, T2, R1 - L1, B2 - T2);
  g.font = font(8.5 * K); g.fillStyle = '#6b7782'; g.textAlign = 'right';
  for (let P = 0; P <= c.rated_kW + 1; P += c.rated_kW / 2) g.fillText((P / 1000).toFixed(P ? 1 : 0), L1 - 3 * K, Yq(P) + 3 * K);
  g.textAlign = 'center';
  for (let u = 0; u <= Umax; u += 5) g.fillText(String(u), Xu(u), B2 + 11 * K);
  g.fillText('normalized wind U_n [m/s]', (L1 + R1) / 2, B2 + 22 * K);
  g.fillStyle = '#9aa5b1';
  c.curve_U.forEach((u, i) => { g.beginPath(); g.arc(Xu(u), Yq(c.curve_P[i]), 1.8 * K, 0, 2 * Math.PI); g.fill(); });
  g.strokeStyle = '#c0392b'; g.lineWidth = 1.4 * K; g.beginPath();
  c.sched_U.forEach((u, i) => { const y = Yq(c.sched_P[i]); if (i) g.lineTo(Xu(u), y); else g.moveTo(Xu(u), y); });
  g.stroke();
  g.fillStyle = '#c0392b'; g.beginPath(); g.arc(Xu(s.U), Yq(s.P_model_kW), 4 * K, 0, 2 * Math.PI); g.fill();
  if (s.P_meas_kW !== null && isFinite(s.P_meas_kW)) { g.strokeStyle = '#2471a3'; g.lineWidth = 2 * K; g.beginPath(); g.arc(Xu(s.U), Yq(s.P_meas_kW), 4.5 * K, 0, 2 * Math.PI); g.stroke(); }
}

function drawCost() {
  const c = setup.cost, v = last.state.values;
  const prep = (cv) => {
    cv.hidden = false;
    const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
    const g = cv.getContext('2d');
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  const [g2, W2, H2] = prep($('inset2')), [g, W, H] = prep($('inset'));
  const M = (x) => (x / 1e6).toFixed(x >= 1e7 ? 1 : 2);
  // LEFT: the components, largest first (the ten largest and the rest as "others")
  const items = c.components.map((n, i) => [n, c.cost_usd[i]]).sort((a, b) => b[1] - a[1]);
  const top = items.slice(0, 10), rest = items.slice(10).reduce((s, x) => s + x[1], 0);
  if (rest > 0) top.push(['others (' + (items.length - 10) + ')', rest]);
  g2.fillStyle = '#34495e'; g2.font = font(11 * K); g2.textAlign = 'left';
  g2.fillText('turbine ' + M(c.turbine_usd) + ' M USD', 6 * K, 15 * K);
  g2.font = font(9 * K); g2.fillStyle = '#6b7782';
  g2.fillText('your turbine_cost, by component', 6 * K, 28 * K);
  const L2 = 6 * K, R2 = W2 - 8 * K, T2 = 38 * K, rowh = Math.min(22 * K, (H2 - T2 - 8 * K) / top.length);
  const xmax = top[0][1];
  top.forEach(([n, x], i) => {
    const y = T2 + i * rowh, bw = (R2 - L2) * x / xmax;
    g2.fillStyle = n === 'tower' ? '#c0392b' : '#5d8aa8';
    g2.fillRect(L2, y + 0.45 * rowh, Math.max(1, bw), 0.42 * rowh);
    g2.fillStyle = '#34495e'; g2.font = font(8.5 * K);
    g2.fillText(n + '  ' + M(x) + ' (' + Math.round(100 * x / c.turbine_usd) + ' %)', L2, y + 0.4 * rowh);
  });
  // RIGHT, top: the LCOE at P50 and P90
  g.fillStyle = '#34495e'; g.font = font(11 * K); g.textAlign = 'left';
  g.fillText('cost of energy at ' + c.site_name, 6 * K, 15 * K);
  g.font = font(9 * K); g.fillStyle = '#6b7782';
  g.fillText('your aep, plant_lcoe, uncertainty (one turbine)', 6 * K, 28 * K);
  g.fillStyle = '#34495e'; g.font = font(10 * K);
  g.fillText('LCOE  P50 ' + c.lcoe_P50.toFixed(1) + '   P90 ' + c.lcoe_P90.toFixed(1) + ' USD/MWh', 6 * K, 44 * K);
  g.font = font(8.5 * K); g.fillStyle = '#6b7782';
  g.fillText('net ' + Math.round(c.net_MWh).toLocaleString('en-US') + ' MWh/yr, CF ' + c.CF.toFixed(2)
             + ', \u03c3 ' + (100 * c.sigma).toFixed(1) + ' %', 6 * K, 57 * K);
  // RIGHT, middle: the tornado, bars from the low to the high LCOE around P50 (axis from zero)
  const tL = 52 * K, tR = W - 10 * K, tT = 80 * K, n = c.tornado_names.length, th = 14 * K;
  const hi = Math.max(c.lcoe_P90, ...c.tornado_high, ...c.tornado_low);
  const step = niceStep(hi / 4), xm = Math.ceil(1.1 * hi / step) * step;
  const X = (x) => tL + Math.max(0, x) / xm * (tR - tL);
  g.font = font(8.5 * K); g.textAlign = 'right'; g.fillStyle = '#34495e';
  g.textAlign = 'left';
  g.fillText('tornado: each input \u00b1' + Math.round(100 * c.delta) + ' % (line: P50)', 6 * K, tT - 4 * K);
  c.tornado_names.forEach((nm, i) => {
    const y = tT + 4 * K + i * th, a = c.tornado_low[i], b = c.tornado_high[i];
    g.fillStyle = '#34495e'; g.textAlign = 'right'; g.fillText(nm, tL - 4 * K, y + 8 * K);
    g.fillStyle = '#5d8aa8'; g.fillRect(X(Math.min(a, b)), y + 2 * K, Math.max(1, X(Math.max(a, b)) - X(Math.min(a, b))), th - 5 * K);
  });
  const tB = tT + 4 * K + n * th;
  g.strokeStyle = '#2c3e50'; g.lineWidth = 1.2; g.beginPath(); g.moveTo(X(c.lcoe_P50), tT); g.lineTo(X(c.lcoe_P50), tB); g.stroke();
  g.strokeStyle = '#95a5a6'; g.lineWidth = 1; g.beginPath(); g.moveTo(tL, tB); g.lineTo(tR, tB); g.stroke();
  g.fillStyle = '#6b7782'; g.textAlign = 'center';
  for (let x = 0; x <= xm + 1e-9; x += step) g.fillText(fmtTick(+x.toPrecision(3)), X(x), tB + 10 * K);
  g.fillText('LCOE [USD/MWh]', 0.5 * (tL + tR), tB + 21 * K);
  // RIGHT, bottom: the running numbers
  let y = tB + 38 * K;
  g.textAlign = 'left'; g.fillStyle = '#34495e'; g.font = font(9.5 * K);
  g.fillText('made ' + (v.E_MWh || 0).toFixed(2) + ' MWh, worth ' + (v.worth_k || 0).toFixed(2) + ' k USD', 6 * K, y);
  if (c.fatigue) {
    y += 16 * K;
    g.fillText('tower fatigue cost per MWh:', 6 * K, y);
    const rows = [['this turbine', v.fat_per_MWh || 0, '#c0392b'], ['as designed', c.c_design, '#7f8c8d']];
    if (v.fat_per_MWh_twin !== undefined) rows.splice(1, 0, ['undamped twin', v.fat_per_MWh_twin, '#e67e22']);
    const fm = Math.max(2 * c.c_design, ...rows.map((r) => r[1])), bL = 86 * K, bR = W - 44 * K;
    rows.forEach(([nm, x, col]) => {
      y += 13 * K;
      g.fillStyle = '#34495e'; g.font = font(8.5 * K); g.fillText(nm, 6 * K, y);
      g.fillStyle = col; g.fillRect(bL, y - 8 * K, Math.max(1, (bR - bL) * x / fm), 8 * K);
      g.fillStyle = '#34495e'; g.fillText(x.toFixed(2), bR + 3 * K, y);
    });
    y += 13 * K;
    g.font = font(8 * K); g.fillStyle = '#6b7782';
    g.fillText('USD/MWh; damage x part cost, a simplification', 6 * K, y);
  }
}

function drawCampbell() {
  const c = setup.campbell, v = last.state.values, n = Math.max(0, v.rpm || 0);
  const prep = (cv) => {
    cv.hidden = false;
    const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
    const g = cv.getContext('2d');
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
    return [g, W, H];
  };
  const [g2, W2] = prep($('inset2')), [g, W, H] = prep($('inset'));
  const rpm = c.rpm, nlo = c.range_rpm[0], nhi = c.range_rpm[1], xhi = rpm[rpm.length - 1];
  const at = (f, x) => {                       // linear interpolation of a curve at speed x
    if (x <= rpm[0]) return f[0];
    for (let i = 1; i < rpm.length; i++) if (x <= rpm[i]) return f[i - 1] + (f[i] - f[i - 1]) * (x - rpm[i - 1]) / (rpm[i] - rpm[i - 1]);
    return f[f.length - 1];
  };
  // the frequency scale: the first flap, first edge and tower lines with room above (the second
  // flap mode is drawn only if it fits)
  let top = 0;
  c.curves.forEach((cu) => { if (cu.kind !== 'flap2') top = Math.max(top, ...cu.f); });
  const fstep = niceStep(1.25 * top / 5), fmax = Math.ceil(1.25 * top / fstep) * fstep;
  const L = 42 * K, R = W - 10 * K, T = 52 * K, B = H - 34 * K;
  const X = (x) => L + x / xhi * (R - L), Y = (f) => B - Math.min(f, fmax) / fmax * (B - T);
  g.fillStyle = '#34495e'; g.font = font(11 * K); g.textAlign = 'left';
  g.fillText('Campbell diagram', 6 * K, 15 * K);
  let lx = 6 * K;                               // the legend: words in their lines' colors
  g.font = font(9 * K);
  [['tower', '#2c3e50'], ['flap', '#2471a3'], ['edge', '#27ae60'], ['whirl (dots)', '#8e44ad'], ['crossings', '#c0392b']].forEach(([w, col]) => {
    if ((w === 'whirl (dots)' && !c.whirl) || (w === 'crossings' && !c.crossings.length)) return;
    if ((w === 'tower' && !c.curves.some((k) => k.kind.startsWith('tower'))) || ((w === 'flap' || w === 'edge') && !c.curves.some((k) => k.kind.startsWith(w)))) return;
    g.fillStyle = col; g.fillText(w, lx, 30 * K); lx += g.measureText(w).width + 8 * K;
  });
  // operating range, grid and axes
  g.fillStyle = 'rgba(52,73,94,0.07)'; g.fillRect(X(nlo), T, X(nhi) - X(nlo), B - T);
  g.strokeStyle = '#e3e8ec'; g.lineWidth = 1;
  for (let f = fstep; f < fmax + 1e-9; f += fstep) { g.beginPath(); g.moveTo(L, Y(f)); g.lineTo(R, Y(f)); g.stroke(); }
  g.strokeStyle = '#95a5a6'; g.strokeRect(L, T, R - L, B - T);
  g.fillStyle = '#6b7782'; g.font = font(8.5 * K); g.textAlign = 'right';
  for (let f = 0; f < fmax + 1e-9; f += fstep) g.fillText(fmtTick(+f.toPrecision(3)), L - 3 * K, Y(f) + 3 * K);
  const xstep = niceStep(xhi / 5);
  g.textAlign = 'center';
  for (let x = 0; x <= xhi + 1e-9; x += xstep) g.fillText(fmtTick(+x.toPrecision(3)), X(x), B + 11 * K);
  g.fillText('operating range', X(0.5 * (nlo + nhi)), T - 3 * K);
  g.fillStyle = '#34495e'; g.font = font(9.5 * K);
  g.fillText('rotor speed n [rpm]', 0.5 * (L + R), H - 6 * K);
  g.save(); g.translate(11 * K, 0.5 * (T + B)); g.rotate(-Math.PI / 2); g.fillText('frequency f [Hz]', 0, 0); g.restore();
  g.save(); g.beginPath(); g.rect(L, T, R - L, B - T); g.clip();
  // the rotor orders f = h n / 60
  g.strokeStyle = '#b8c2cc'; g.lineWidth = 1; g.fillStyle = '#7f8c8d'; g.font = font(8.5 * K); g.textAlign = 'left';
  c.harmonics.forEach((h) => {
    const xe = Math.min(xhi, 60 * fmax / h);
    g.beginPath(); g.moveTo(X(0), Y(0)); g.lineTo(X(xe), Y(h * xe / 60)); g.stroke();
    const lab = h + 'P';
    if (xe < xhi) g.fillText(lab, Math.min(X(xe) + 2 * K, R - 16 * K), T + 10 * K); else g.fillText(lab, R - 16 * K, Y(h * xe / 60) - 3 * K);
  });
  // whirl (Coleman): dots
  if (c.whirl) {
    g.fillStyle = '#8e44ad';
    c.whirl.forEach((fs, i) => fs.forEach((f) => { if (f <= fmax) { g.beginPath(); g.arc(X(rpm[i]), Y(f), 1.6 * K, 0, 2 * Math.PI); g.fill(); } }));
  }
  // the frequency lines
  c.curves.forEach((cu) => {
    const [col, dash] = CAMPBELL_STYLE[cu.kind] || ['#34495e', []];
    if (Math.min(...cu.f) > fmax) return;
    g.setLineDash(dash.map((d) => d * K)); g.strokeStyle = col; g.lineWidth = 1.8 * K;
    g.beginPath(); cu.f.forEach((f, i) => (i ? g.lineTo(X(rpm[i]), Y(f)) : g.moveTo(X(rpm[i]), Y(f)))); g.stroke();
  });
  g.setLineDash([]);
  // crossings inside the range
  g.strokeStyle = '#c0392b'; g.lineWidth = 1.6 * K;
  c.crossings.forEach((x) => {
    const f = at(c.curves[x.curve].f, x.rpm);
    if (f <= fmax) { g.beginPath(); g.arc(X(x.rpm), Y(f), 4 * K, 0, 2 * Math.PI); g.stroke(); }
  });
  // the current rotor speed
  g.strokeStyle = '#e67e22'; g.lineWidth = 2 * K;
  g.beginPath(); g.moveTo(X(Math.min(n, xhi)), T); g.lineTo(X(Math.min(n, xhi)), B); g.stroke();
  g.restore();
  g.fillStyle = '#e67e22'; g.font = font(9 * K); g.textAlign = n > 0.6 * xhi ? 'right' : 'left';
  g.fillText('now ' + fmt(n) + ' rpm', X(Math.min(n, xhi)) + (n > 0.6 * xhi ? -3 : 3) * K, B - 4 * K);
  // ---- left canvas: the frequencies at the current speed ----
  const rows = [['at the current rotor speed', '#34495e', 10.5], ['n = ' + fmt(n) + ' rpm, 1P = ' + fmt(n / 60) + ' Hz', '#6b7782', 8.5]];
  const near = (f) => {                         // nearest rotor order and the distance to it
    if (n <= 0.01) return '';
    let best = null;
    c.harmonics.forEach((h) => { const e = h * n / 60, d = (f - e) / e; if (best === null || Math.abs(d) < Math.abs(best[1])) best = [h, d]; });
    return '  ' + best[0] + 'P ' + (best[1] >= 0 ? '+' : '\u2212') + Math.abs(100 * best[1]).toFixed(0) + '%';
  };
  c.curves.forEach((cu) => {
    const f = at(cu.f, Math.min(n, xhi));
    rows.push([cu.label + ' ' + f.toFixed(3) + ' Hz' + near(f), (CAMPBELL_STYLE[cu.kind] || ['#34495e'])[0], 8]);
  });
  if (c.whirl) {
    const i = rpm.reduce((b, x, k) => (Math.abs(x - n) < Math.abs(rpm[b] - n) ? k : b), 0), w = c.whirl[i];
    rows.push(['whirl ' + w.slice(0, 3).map((f) => f.toFixed(2)).join(', ') + ' Hz', '#8e44ad', 8.5]);
  }
  rows.push(['', '#000', 6]);
  if (c.window) {
    const w = c.window;
    rows.push(['tower: ' + w.regime + (c.tower_base ? ' (' + c.tower_base + ')' : ''), '#2c3e50', 8.5]);
    rows.push(['clearance ' + (100 * w.clearance).toFixed(0) + ' % (needs ' + (100 * w.margin).toFixed(0) + ' %)', w.ok ? '#27ae60' : '#c0392b', 8.5]);
  }
  if (c.crossings.length) {
    rows.push(['crossings in the range:', '#c0392b', 8.5]);
    c.crossings.forEach((x) => rows.push(['  ' + c.curves[x.curve].label + ' \u00d7 ' + x.harmonic + 'P at ' + x.rpm.toFixed(1) + ' rpm', '#c0392b', 8.5]));
  }
  let y = 14 * K;
  rows.forEach(([txt, col, fs]) => { g2.fillStyle = col; g2.font = font(fs * K); g2.textAlign = 'left'; g2.fillText(txt, 6 * K, y); y += (fs + 4.5) * K; });
}

// ---------------------------------------------------------------------------
// Bending blades (level 05): the source sends the flapwise deflection delta at fractions of the
// blade length (setup.bend.fracs; state.defl_m, quasi-static: your tip_deflection; from level 07b
// state.defl_b, one list per blade, vibrating: your newmark_modal); each vertex of a blade's mesh
// moves along the blade's flap axis (blade frame x) by delta interpolated at its span position.
// ---------------------------------------------------------------------------
let bendOrig = null, bendLast = null;
function bendGeo(geo, defl) {
  const b = setup.bend, pos = geo.attributes.position;
  const fr = [0].concat(b.fracs), dv = [0].concat(defl);
  for (let i = 0; i < pos.count; i++) {
    const f = (bendOrig[3 * i + 2] - b.root_m) / b.length_m;
    let k = 1;
    while (k < fr.length - 1 && fr[k] < f) k++;
    const w = Math.max(0, Math.min(1, (f - fr[k - 1]) / (fr[k] - fr[k - 1])));
    pos.array[3 * i] = bendOrig[3 * i] + dv[k - 1] + w * (dv[k] - dv[k - 1]);
  }
  pos.needsUpdate = true;
  geo.computeBoundingSphere();
}
function updateBend(st) {
  const b = setup && setup.bend;
  const each = st.defl_b, defl = st.defl_m;
  if (!b || !(each || defl) || !T.bladeGeos) return;
  const key = each || defl;
  if (key === bendLast) return;
  bendLast = key;
  if (!bendOrig) bendOrig = Float32Array.from(T.bladeGeos[0].attributes.position.array);
  T.bladeGeos.forEach((g, k) => bendGeo(g, each ? (each[k] || each[0]) : defl));
}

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
    updatePowerFlow(running ? wallDt : 0, st.values.power_MW);
    updateBend(st);
    T.yaw.rotation.z = heading(yawNow);
    // each blade at its own pitch (level 09b); faster than real time the drawn azimuth is not the
    // simulated one, so the offsets would land on the wrong blades: draw the collective pitch then
    const pMean = st.pitch_deg.reduce((s, p) => s + p, 0) / st.pitch_deg.length;
    st.pitch_deg.forEach((p, k) => { if (T.pitch[k]) T.pitch[k].rotation.z = -(last.speed <= 1 ? p : pMean) * DEG; });
    const v = st.values;
    $('overlay').textContent = (st.day ? hhmm(st.day.clock_h * 3600) + ' UTC   ' : '') + S.title + '\n' +
      'rotor speed ' + fmt(v.rpm ?? 0) + ' rpm   pitch ' + fmt(st.pitch_deg[0]) + ' deg' +
      (v.U !== undefined ? '\nwind ' + fmt(v.U) + ' m/s' : '') +
      (v.power_MW !== undefined ? '   power ' + fmt(v.power_MW) + ' MW' : '') +
      (v.mode !== undefined ? '   ' + (['parked', 'starting', 'running', 'stopping'][v.mode] ?? ('mode ' + v.mode)) +
        (v.brake_on ? ', brake on' : '') :
       v.region !== undefined ? '   ' + ({0: 'parked', 2: 'region 2 (below rated)', 3: 'region 3 (above rated)'}[v.region] ?? ('region ' + v.region)) : '') +
      '\nnacelle position ' + fmt(yawNow) + ' deg';
    drawCompass(st.wind_from_deg ?? yawNow);
  }
  controls.update();
  renderer.render(scene3, camera);
  drawCharts();
  drawXY();
  drawInset();
}

// ---------------------------------------------------------------------------
// 4. Right column: controls, signal table, capabilities, notes
// ---------------------------------------------------------------------------
function post(msg) {
  return fetch('/control', { method: 'POST', body: JSON.stringify(msg) }).then((r) => r.json());
}
$('play').onclick = () => post({ cmd: last && last.paused ? 'play' : 'pause' });
$('reset').onclick = () => { for (const k in hist) hist[k] = []; lastX = -Infinity; post({ cmd: 'reset' }); };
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
  // the signal table, grouped by the module that provides each signal
  const rows = [];
  let fam = null;
  for (const [k, c] of Object.entries(setup.channels)) {
    if (c.hidden) continue;                              // drawn only with another signal
    if ((c.family || '') !== fam) {
      fam = c.family || '';
      rows.push('<div class="fam">' + (setup.families && setup.families[fam] ? setup.families[fam] : fam) + '</div>');
    }
    rows.push('<div class="chanrow"><label><input type="checkbox" data-chan="' + k + '"> ' + c.label + ' ' + symbolHTML(c.sym) +
      '</label><span class="val" data-val="' + k + '">-</span><span class="unit">' + unitText(c.unit) + '</span></div>');
  }
  $('channels').innerHTML = rows.join('');
  document.querySelectorAll('[data-chan]').forEach((cb) => cb.onchange = () => chooseChart(cb));
  // the first eight available signals: the source's own choice, then the usual order, then the rest
  const order = (setup.plot_first || []).concat(PREFERRED, Object.keys(setup.channels));
  for (const k0 of order) {
    if (chosen.length >= MAX_CHARTS) break;
    const k = itemOf(k0);
    if (setup.channels[k0] && !chosen.some((c) => c.k === k)) chosen.push({ k: k, user: false });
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
const PREFERRED = ['U', 'power_MW', 'rpm', 'pitch', 'Cp', 'thrust_kN', 'lambda', 'region', 'mode'];
let chosen = [];                         // [{k, user}] in chart order; user: checked by hand
// Linked signals (setup.groups, e.g. the torques on the rotor): each keeps its own checkbox under its
// family; checking one checks (and highlights) them all and plots them on ONE chart, item "g:<name>".
const LINE_COLORS = ['#1f5f99', '#d35400', '#8e44ad', '#16a085'];
const TWIN_GRAY = '#95a5a6';            // a group's "gray" members (level 08's undamped twin)
// the line color of member k (index j among the chart's members) of group grp
function memberColor(grp, k, j) {
  return grp && (grp.gray || []).includes(k) ? TWIN_GRAY : LINE_COLORS[j % LINE_COLORS.length];
}
function groupOf(k) {
  for (const [name, gr] of Object.entries(setup.groups || {})) if (gr.members.includes(k)) return name;
  return null;
}
function itemOf(k) { const gname = groupOf(k); return gname ? 'g:' + gname : k; }
function membersOf(item) {
  if (!item.startsWith('g:')) return [item];
  return setup.groups[item.slice(2)].members.filter((m) => setup.channels[m]);
}
function syncChecks() {
  document.querySelectorAll('[data-chan]').forEach((cb) => {
    const item = itemOf(cb.dataset.chan), on = chosen.some((c) => c.k === item);
    cb.checked = on;
    const row = cb.closest('.chanrow');
    if (row) {
      row.classList.toggle('linked', on && item.startsWith('g:'));
      const j = membersOf(item).indexOf(cb.dataset.chan);
      const grp = item.startsWith('g:') ? setup.groups[item.slice(2)] : null;
      row.style.setProperty('--linecolor', on && grp ? memberColor(grp, cb.dataset.chan, j) : 'transparent');
    }
  });
}
function chooseChart(cb) {
  const k = itemOf(cb.dataset.chan);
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
let TITLE_FS = 12, titleNeed = 12;           // common title size (px before the 1.25 scale)
function drawCharts() {
  TITLE_FS = Math.min(12, titleNeed); titleNeed = 12;
  const day = last && last.state.day;
  // the day's speed against real time (level 11) or the engine's speed: the window covers the same
  // wall-clock time either way
  const speed = day ? day.rate * 60 * last.speed : (last ? last.speed : 1);
  const win = parseFloat($('window').value) * speed;
  $('winlabel').textContent = speed > 1 ? 'x ' + Math.round(speed) + (day ? ' (the day)' : ' (speed)') + ' = ' + fmtTime(win) + ' shown' : '';
  let tEnd = 0;
  for (const [k] of charts) { const h = hist[membersOf(k)[0]] || []; if (h.length) tEnd = Math.max(tEnd, h[h.length - 1][0]); }
  const t0 = Math.max(0, tEnd - win);
  const n = charts.length, firstBottom = n - (n % 2 === 0 ? 2 : 1);
  charts.forEach(([k, c], idx) => {
    const g = c.getContext('2d'), s = devicePixelRatio;
    // the chart's spec: one signal, or a linked group (its label; the widest member scale; every
    // member's reference line; the first member is the main line, the others are drawn with it)
    const mem = membersOf(k), c0 = setup.channels[mem[0]];
    const grp = mem.length === 1 ? null : setup.groups[k.slice(2)];
    const allLevels = [...new Set(mem.flatMap((m) => setup.channels[m].levels || []))].sort((a, b) => a - b);
    const ch = mem.length === 1 ? c0 : {
      label: grp.label, sym: '', unit: c0.unit, levels: allLevels.length ? allLevels : undefined,
      max: Math.max(...mem.map((m) => setup.channels[m].max ?? -Infinity)),
      min: Math.min(...mem.map((m) => setup.channels[m].min ?? Infinity)), span: c0.span,
      // a fixed range [lo, hi] (absolute limits, or the known extent of a replayed day): the widest of the members'
      range: mem.some((m) => setup.channels[m].range)
        ? [Math.min(...mem.map((m) => (setup.channels[m].range || [Infinity])[0])),
           Math.max(...mem.map((m) => (setup.channels[m].range || [0, -Infinity])[1]))] : undefined,
      refs: mem.map((m) => setup.channels[m].ref).filter((r) => r), tick: c0.tick };
    if (ch.max === -Infinity) delete ch.max;
    if (ch.min === Infinity) delete ch.min;
    const h = hist[mem[0]] || [];
    const bottom = idx >= firstBottom;
    g.setTransform(s, 0, 0, s, 0, 0);
    const aboveRef = mem.some((m) => (setup.channels[m].ref || {}).place === 'above');
    const w = c.width / s, hh = c.height / s, L = 62, B = bottom ? 22 : 6, top = aboveRef ? 36 : 22;
    g.clearRect(0, 0, w, hh);
    const pts = h.filter((p) => p[0] >= t0 && p[1] !== null);
    // other signals drawn on the same chart ("with", e.g. the pitch demand with the pitch)
    const extra = mem.slice(1).map((k2) => [k2, (hist[k2] || []).filter((p) => p[0] >= t0 && p[1] !== null)]);
    let lo = 0, hi = 0;
    for (const [, ep] of extra) for (const p of ep) { lo = Math.min(lo, p[1]); hi = Math.max(hi, p[1]); }
    for (const p of pts) {
      lo = Math.min(lo, p[1], p.length > 2 ? p[2] : p[1]);
      hi = Math.max(hi, p[1], p.length > 2 ? p[3] : p[1]);
    }
    const levels = ch.levels;                           // a discrete state: fixed scale, a tick per level
    if (ch.range) {                                     // a fixed range, used exactly
      lo = ch.range[0]; hi = ch.range[1];
      if (hi - lo < 1e-12) hi = lo + 1;
    } else if (ch.span) {                                      // a compass angle (zero means nothing): a fixed span
      let dlo = Infinity, dhi = -Infinity;              // centered on the data, in steps of 10
      for (const [, ep] of extra) for (const p of ep) { dlo = Math.min(dlo, p[1]); dhi = Math.max(dhi, p[1]); }
      for (const p of pts) { dlo = Math.min(dlo, p[1]); dhi = Math.max(dhi, p[1]); }
      const c = isFinite(dlo) ? 10 * Math.round((dlo + dhi) / 20) : 0;
      lo = c - ch.span / 2; hi = c + ch.span / 2;
    } else if (levels) {
      const pad = 0.12 * (levels[levels.length - 1] - levels[0] || 1);
      lo = levels[0] - pad; hi = levels[levels.length - 1] + pad;
    } else {
      if (lo < 0 && -lo < 0.02 * hi) lo = 0;            // a tiny negative dip (start-up): keep the zero
      if (ch.min !== undefined && ch.min < lo) lo = ch.min;   // a signed quantity's fixed lower limit
      if (ch.max !== undefined && ch.max > hi) hi = ch.max;   // a design scale (e.g. 1.2 x lambda*)
      else {
        if (hi - lo < 1e-12) hi = lo + 1;
        hi += 0.05 * (hi - lo);
      }
    }
    const X = (t) => L + (w - L - 8) * (t - t0) / Math.max(win, 1e-9);
    const Y = (v) => top + (hh - top - B) * (1 - (v - lo) / (hi - lo));
    g.strokeStyle = '#e3e7eb'; g.lineWidth = 1; g.beginPath();      // light time grid every 1/5 window
    for (let i = 1; i < 5; i++) { const x = L + (w - L - 8) * i / 5; g.moveTo(x, top); g.lineTo(x, hh - B); }
    g.stroke();
    g.strokeStyle = '#99a4ae'; g.beginPath(); g.moveTo(L, top); g.lineTo(L, hh - B); g.lineTo(w - 8, hh - B); g.stroke();
    g.fillStyle = '#34495e'; g.font = font(11); g.textAlign = 'right';
    if (levels) {                                       // every level labeled, with a light line
      g.strokeStyle = '#e3e7eb'; g.beginPath();
      for (const lv of levels) { g.moveTo(L, Y(lv)); g.lineTo(w - 8, Y(lv)); }
      g.stroke();
      const step = Math.max(1, Math.ceil(levels.length * 12 / Math.max(hh - top - B, 1)));
      levels.forEach((lv, i) => { if (i % step === 0 || i === levels.length - 1) g.fillText(String(lv), L - 4, Y(lv) + 4); });
    } else {                                            // 2-3 round ticks with light grid lines
      const ystep = ch.tick || niceStep((hi - lo) / 3);
      g.strokeStyle = '#eceff2'; g.beginPath();
      for (let yt = Math.ceil(lo / ystep - 1e-9) * ystep; yt <= hi + 1e-9; yt += ystep) {
        g.moveTo(L, Y(yt)); g.lineTo(w - 8, Y(yt));
      }
      g.stroke();
      for (let yt = Math.ceil(lo / ystep - 1e-9) * ystep; yt <= hi + 1e-9; yt += ystep) {
        g.fillText(fmtTick(yt), L - 4, Y(yt) + 4);
      }
    }
    g.textAlign = 'left';
    if (bottom) {                                       // time labels on the bottom row only
      g.fillText(day ? hhmm(t0) : fmtTime(t0), L, hh - 4);
      g.textAlign = 'right'; g.fillText(day ? 'time of day ' + hhmm(tEnd) + ' UTC' : 'time ' + fmtTime(tEnd), w - 8, hh - 4); g.textAlign = 'left';
    }
    const refs = ch.refs || (ch.ref ? [ch.ref] : []);
    const inTitle = refs.filter((r) => r.place !== 'above').map((r) => r.label);
    const avail = w - L - 12;                           // title width available (px)
    if (mem.length > 1) {                               // linked chart: each member named in its color
      // "<group>: " then each member's short name in its line color (resisting torques shown positive)
      const gnames = grp.names || [];
      const parts = mem.map((m) => {
        const j = grp.members.indexOf(m);
        return (gnames[j] || setup.channels[m].label.split(' (')[0]);
      }).map((s, j) => s + (j < mem.length - 1 ? ',' : ''));
      const head = grp.label + ': ';
      const tail0 = (ch.unit ? '[' + ch.unit + ']' : '') + (inTitle.length ? ' (' + inTitle.join('; ') + ')' : '');
      let fs = 12;
      for (; fs > 8; fs -= 0.5) { g.font = font(fs); if (g.measureText(head + parts.join(' ') + ' ' + tail0).width <= avail) break; }
      titleNeed = Math.min(titleNeed, fs); fs = TITLE_FS;
      g.font = font(fs); g.textAlign = 'left';
      let xt = L + 4;
      g.fillStyle = '#34495e'; g.fillText(head, xt, 16); xt += g.measureText(head).width;
      parts.forEach((txt, j) => {
        g.fillStyle = memberColor(grp, mem[j], j); g.fillText(txt, xt, 16);
        xt += g.measureText(txt + ' ').width;
      });
      g.fillStyle = '#34495e';
      const tail = (ch.unit ? '[' + ch.unit + ']' : '') + (inTitle.length ? ' (' + inTitle.join('; ') + ')' : '');
      if (tail) g.fillText(tail, xt, 16);
    } else {
      g.font = font(12);
      let lab = ch.label + (inTitle.length ? ' (' + inTitle.join('; ') + ')' : '');
      if (g.measureText(lab + ' ' + ch.sym + ' [' + ch.unit + ']').width > avail) lab = ch.label.split(' (')[0] + (inTitle.length ? ' (' + inTitle.join('; ') + ')' : '');
      let fs = 12;
      for (; fs > 8; fs -= 0.5) { g.font = font(fs); if (g.measureText(lab + ' ' + ch.sym + ' [' + ch.unit + ']').width <= avail) break; }
      titleNeed = Math.min(titleNeed, fs);
      drawLabel(g, L + 4, 16, lab, ch.sym, ch.unit, TITLE_FS);
    }
    for (const ref of refs) {                           // dotted lines at design values
      if (ref.value < lo || ref.value > hi) continue;
      const yr = Y(ref.value);
      g.save(); g.strokeStyle = '#7f8c8d'; g.lineWidth = 1.2; g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(L, yr); g.lineTo(w - 8, yr); g.stroke(); g.restore();
      if (ref.place === 'above') {                      // a limit the data never reach: text above it
        g.fillStyle = '#6b7782'; g.font = font(10); g.textAlign = 'right';
        g.fillText(ref.label, w - 10, yr - 4); g.textAlign = 'left'; g.fillStyle = '#34495e';
      }
    }
    // min-max envelope (fast cycles); a point without one (the signal did not change during
    // that frame) closes the band to the line there, so the band never bridges a quiet stretch
    const band = pts.map((p) => (p.length > 2 ? p : [p[0], p[1], p[1], p[1]]));
    // the traces stay inside the plot area (a fixed range may not hold every value, e.g. a parked spell)
    g.save(); g.beginPath(); g.rect(L, top - 1, w - 8 - L, hh - B - top + 2); g.clip();
    if (!levels && pts.some((p) => p.length > 2) && band.length > 1) {
      g.fillStyle = 'rgba(31,95,153,0.18)'; g.beginPath();
      band.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[3])) : g.moveTo(X(p[0]), Y(p[3]))));
      for (let i = band.length - 1; i >= 0; i--) g.lineTo(X(band[i][0]), Y(band[i][2]));
      g.closePath(); g.fill();
    }
    extra.forEach(([k2, ep], j) => {                    // drawn first, under the main signal
      const col = memberColor(grp, k2, j + 1);
      if (grp && (grp.dots || []).includes(k2)) {       // as dots every 7 px: visible where lines overlap
        g.fillStyle = col;
        let xlast = -1e9;
        for (const p of ep) {
          const xp = X(p[0]);
          if (xp - xlast >= 7) { g.beginPath(); g.arc(xp, Y(p[1]), 2.4, 0, 2 * Math.PI); g.fill(); xlast = xp; }
        }
        return;
      }
      g.strokeStyle = col; g.lineWidth = 1.6; g.beginPath();
      ep.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
      g.stroke();
    });
    g.strokeStyle = '#1f5f99'; g.lineWidth = 2; g.beginPath();
    if (levels) {                                       // a discrete state changes in steps
      pts.forEach((p, i) => { if (i) g.lineTo(X(p[0]), Y(pts[i - 1][1])); i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1])); });
    } else {
      pts.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
    }
    g.stroke();
    if (pts.length) {                                  // the newest value as a dot, with its number
      const p = pts[pts.length - 1];
      g.fillStyle = '#1f5f99'; g.beginPath(); g.arc(X(p[0]), Y(p[1]), 3, 0, 2 * Math.PI); g.fill();
    }
    g.restore();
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
  if (!list.length) { $('xy').innerHTML = '<div class="hint">none yet: they come with the steady operating point (modules T and C)</div>'; return; }
  for (const spec of list) {
    const c = document.createElement('canvas');
    $('xy').appendChild(c);
    xyCharts.push([spec, c]);
    trail[spec.key] = [];
  }
  sizeXY();
}
function sizeXY() {                        // two per row, filling the right column
  const w = Math.max(240, Math.floor(($('xy').clientWidth - 10) / 2)), h = 250;
  for (const [, c] of xyCharts) {
    c.width = w * devicePixelRatio; c.height = h * devicePixelRatio; c.style.width = w + 'px'; c.style.height = h + 'px';
  }
}
new ResizeObserver(() => sizeXY()).observe($('xy'));
function niceStep(raw) {                 // 1, 2 or 5 x 10^k, the round step nearest above raw
  const e = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 1e-12))));
  for (const m of [1, 2, 5, 10]) if (m * e >= raw) return m * e;
  return 10 * e;
}
function fmtTick(v) { return Math.abs(v) < 1e-9 ? '0' : String(+v.toFixed(6)); }
function drawXY() {
  if (!last) return;
  const v = last.state.values;
  for (const [spec, c] of xyCharts) {
    const g = c.getContext('2d'), s = devicePixelRatio, w = c.width / s, hh = c.height / s;
    g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, w, hh);
    const L = 58, B = 42, top = 38, Rm = 12;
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
    g.fillStyle = '#34495e'; g.font = font(11); g.textAlign = 'right';
    g.fillText(fmt(ymax), L - 3, top + 4); g.fillText(fmt(ymin), L - 3, hh - B);
    // x ticks at round steps (e.g. every 5 m/s on a wind axis), with light grid lines
    const xstep = niceStep((xmax - xmin) / 6);
    g.textAlign = 'center';
    for (let xt = Math.ceil(xmin / xstep - 1e-9) * xstep; xt <= xmax + 1e-9; xt += xstep) {
      const xp = X(xt);
      g.strokeStyle = '#eceff2'; g.beginPath(); g.moveTo(xp, top); g.lineTo(xp, hh - B); g.stroke();
      g.strokeStyle = '#99a4ae'; g.beginPath(); g.moveTo(xp, hh - B); g.lineTo(xp, hh - B + 4); g.stroke();
      g.fillText(fmtTick(xt), xp, hh - B + 16);
    }
    g.textAlign = 'left';
    drawLabel(g, L, hh - 5, spec.x.label, spec.x.sym, spec.x.unit, 11);
    drawLabel(g, 4, 16, spec.y.label, spec.y.sym, spec.y.unit, 11);
    if (spec.note) { g.font = font(10); g.fillStyle = '#6b7782'; g.textAlign = 'right';
                     g.fillText(spec.note, w - Rm, 32); g.textAlign = 'left'; g.fillStyle = '#34495e'; }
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
Promise.all([fetch('/scene.json').then((r) => r.json()), fetch('/setup.json').then((r) => r.json()), FONTS_READY])
  .then(([sc, su]) => {
    S = sc; setup = su;
    if (su.yaw0_deg !== undefined) yawNow = su.yaw0_deg;
    resize();
    buildTurbine(sc);
    buildPowerFlow(sc);
    T.spin.traverse((o) => { o.renderOrder = 2; });   // the rotor after the energy dots: it covers them
    buildSidebar();
    const v = new URLSearchParams(location.search).get('view');   // e.g. /?view=hub
    if (v) setView(v);
    else if (su.day) setView('S');                  // the SCADA day (level 11): from the south, on the real compass
    if (new URLSearchParams(location.search).get('full')) toggleFull();
    const es = new EventSource('/stream');
    es.onmessage = (e) => onFrame(JSON.parse(e.data));
    es.onerror = () => { $('status').textContent = 'lost the connection to Python (is windviz still running?)'; };
    animate();
  });
