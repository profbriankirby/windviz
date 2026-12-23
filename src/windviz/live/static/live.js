// windviz live view -- the page's script (served by windviz.live.server).
//
// 1. Fetch the scene (meshes, rotor placement) and the setup (signals, settings, capabilities).
// 2. Build the turbine as a hierarchy of groups, so each motion is one rotation:
//      yaw    (about the tower axis z)                  -> nacelle and rotor
//      rotor  (at the hub center, shaft tilt about y)   -> hub and spinning group
//      spin   (about the shaft x: 90 deg - psi)         -> one group per blade
//      blade k (about x: -360 k / B deg) -> cone (about y: -cone) -> pitch (about z: -pitch)
//    (the frames and signs are those of windviz.live.mesh's header)
// 3. Receive frames (~30 per second) from /stream; between frames the rotor keeps turning at the
//    frame's rate, so the motion is smooth at the screen's refresh rate.
// 4. Sidebar: play / pause / speed, the source's settings as sliders, signals with live values and
//    strip charts of the checked ones, what is unlocked, notes.
// Every number shown comes from Python; this script only draws.

import * as THREE from 'three';
import { OrbitControls } from '/static/OrbitControls.js';

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;

// Greek letters for signal symbols written in ASCII (e.g. "Omega", "psi_1", "V_tip")
const GREEK = { Omega: 'Ω', omega: 'ω', psi: 'ψ', lambda: 'λ', beta: 'β',
                theta: 'θ', gamma: 'γ', alpha: 'α', rho: 'ρ', sigma: 'σ',
                epsilon: 'ε', tau: 'τ', phi: 'φ', Delta: 'Δ' };
function symbolParts(sym) {            // "V_tip" -> ["V", "tip"]
  if (!sym) return ['', ''];
  const [a, b] = sym.split('_');
  return [GREEK[a] || a, b ? (GREEK[b] || b) : ''];
}
function symbolHTML(sym) {
  const [a, b] = symbolParts(sym);
  return a ? '<i>' + a + '</i>' + (b ? '<sub>' + b + '</sub>' : '') : '';
}

// ---------------------------------------------------------------------------
// 1. Scene
// ---------------------------------------------------------------------------
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);
const scene3 = new THREE.Scene();
scene3.background = new THREE.Color(0xcfe0ee);
scene3.fog = new THREE.Fog(0xcfe0ee, 1, 2e5);         // distances set in buildTurbine
const camera = new THREE.PerspectiveCamera(35, 1, 0.5, 50000);
camera.up.set(0, 0, 1);                                   // z is up (ground frame)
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

let S = null, setup = null;
const T = { yaw: new THREE.Group(), rotor: new THREE.Group(), spin: new THREE.Group(), pitch: [] };

function buildTurbine(sc) {
  const m = sc.meshes;
  const R = sc.R_m, H = sc.hub_height_m;
  // ground or sea, with a 50-m grid for scale
  const size = 60 * Math.max(R, H);                       // far enough that the edge sinks into the fog
  scene3.fog.near = 6 * Math.max(R, H); scene3.fog.far = 28 * Math.max(R, H);
  if (sc.offshore) {
    const sea = new THREE.Mesh(new THREE.PlaneGeometry(size, size),
                               material(0x2f6f8f, { transparent: true, opacity: 0.8, roughness: 0.25 }));
    scene3.add(sea);
  } else {
    const land = new THREE.Mesh(new THREE.PlaneGeometry(size, size), material(0x7f9f6a, { roughness: 0.95 }));
    land.position.z = sc.ground_z_m;
    scene3.add(land);
  }
  const gsize = 50 * Math.ceil(8 * Math.max(R, H) / 50);       // 50-m grid near the turbine only
  const grid = new THREE.GridHelper(gsize, gsize / 50, 0x335566, 0x557788);
  grid.rotation.x = Math.PI / 2;                          // GridHelper lies in x-z: turn it to x-y
  grid.position.z = sc.ground_z_m + 0.05;
  grid.material.opacity = 0.25; grid.material.transparent = true;
  scene3.add(grid);
  // a 1.8-m person and a 12-m bus at the tower base, for scale
  const person = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.25, 1.8, 12), material(0xc0392b));
  person.rotation.x = Math.PI / 2;
  person.position.set(-0.12 * R - 3, -0.08 * R - 2, sc.ground_z_m + 0.9);   // beside the tower base
  const bus = new THREE.Mesh(new THREE.BoxGeometry(12, 2.5, 3.2), material(0xf1c40f));
  bus.position.set(-0.12 * R - 7, -0.08 * R - 10, sc.ground_z_m + 1.6);
  if (!sc.offshore) { scene3.add(person); scene3.add(bus); }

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
  setView('three_quarter');
}

// camera presets: aim at the middle of the turbine, far enough to see it whole
function setView(name) {
  const R = S.R_m, H = S.hub_height_m, zg = S.ground_z_m;
  const bottom = S.offshore ? -0.15 * H : zg;              // offshore: show the monopile at the waterline
  const top = H + R, mid = bottom + 0.5 * (top - bottom);
  const dist = 1.45 * (top - bottom) / (2 * Math.tan(camera.fov * DEG / 2));
  const hc = new THREE.Vector3(...S.hub_center_m);
  const target = new THREE.Vector3(0, 0, mid);
  let pos;
  if (name === 'upwind') pos = new THREE.Vector3(-dist, 0, mid);
  else if (name === 'side') pos = new THREE.Vector3(0, -dist, mid);
  else if (name === 'hub') { target.copy(hc); pos = hc.clone().add(new THREE.Vector3(-1.3 * R, -0.9 * R, 0.3 * R)); }
  else if (name === 'ground') { pos = new THREE.Vector3(-1.5 * R, -1.7 * R, zg + 1.7); target.set(0, 0, H); }   // eye height 1.7 m
  else pos = new THREE.Vector3(-0.88 * dist, -0.47 * dist, mid + 0.08 * dist);
  camera.position.copy(pos);
  controls.target.copy(target);
  controls.update();
}
document.querySelectorAll('#views button').forEach((b) => b.onclick = () => setView(b.dataset.view));

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);

// ---------------------------------------------------------------------------
// 2. Frames from the engine
// ---------------------------------------------------------------------------
let last = null, lastWall = 0;
const hist = {};                       // channel key -> [[t, value], ...]
function onFrame(f) {
  last = f; lastWall = performance.now();
  const st = f.state;
  for (const [k, v] of Object.entries(st.values)) {
    (hist[k] = hist[k] || []).push([st.t_s, v]);
    if (hist[k].length > 40000) hist[k].splice(0, 10000);
  }
  $('play').textContent = f.paused ? 'Play' : 'Pause';
  $('status').textContent = 'simulated time ' + st.t_s.toFixed(1) + ' s  |  ' +
    (f.paused ? 'paused' : 'running') + ' at ' + f.speed + ' x real time' +
    (f.lag_s > 0 ? '  |  behind the clock by ' + f.lag_s.toFixed(1) + ' s' : '');
  const err = $('error');
  const msgs = (f.error ? ['The source stopped: ' + f.error] : []).concat(f.warnings || []);
  err.hidden = msgs.length === 0;
  err.textContent = msgs.join('\n');
  for (const [k, v] of Object.entries(st.values)) {
    const el = document.querySelector('[data-val="' + k + '"]');
    if (el) el.textContent = v === null ? 'n/a' : fmt(v);
  }
}
function fmt(v) {
  const a = Math.abs(v);
  return a >= 1000 ? v.toFixed(0) : a >= 100 ? v.toFixed(1) : a >= 1 ? v.toFixed(2) : v.toPrecision(3);
}

function animate() {
  requestAnimationFrame(animate);
  if (last && S) {
    const st = last.state;
    // keep turning between frames at the frame's rate (at most 0.25 s ahead)
    const dt = last.paused || last.error ? 0 : Math.min((performance.now() - lastWall) / 1000, 0.25) * last.speed;
    const psi = st.psi_deg + st.omega_deg_s * dt;
    T.spin.rotation.x = (90 - psi) * DEG;
    T.yaw.rotation.z = (st.yaw_deg || 0) * DEG;
    st.pitch_deg.forEach((p, k) => { if (T.pitch[k]) T.pitch[k].rotation.z = -p * DEG; });
    $('overlay').textContent = S.title + '\n' +
      'rotor speed ' + fmt(st.values.rpm ?? 0) + ' rpm   pitch ' + fmt(st.pitch_deg[0]) + ' deg';
  }
  controls.update();
  renderer.render(scene3, camera);
  drawCharts();
}

// ---------------------------------------------------------------------------
// 3. Sidebar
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
    d.innerHTML = '<div class="chan"><span>' + inp.label + ' [' + inp.unit + ']</span><span class="val" id="in_' +
      inp.key + '">' + inp.value + '</span></div><input type="range" min="' + inp.min + '" max="' + inp.max +
      '" step="' + inp.step + '" value="' + inp.value + '">';
    const r = d.querySelector('input');
    let pending = null;
    r.oninput = () => {
      $('in_' + inp.key).textContent = r.value;
      clearTimeout(pending);
      pending = setTimeout(() => post({ cmd: 'set', key: inp.key, value: parseFloat(r.value) }), 30);
    };
    $('inputs').appendChild(d);
  }
  $('channels').innerHTML = '';
  for (const [k, c] of Object.entries(setup.channels)) {
    const d = document.createElement('div'); d.className = 'chan';
    d.innerHTML = '<label><input type="checkbox" data-chan="' + k + '"> ' + c.label + ' ' + symbolHTML(c.sym) +
      '</label><span><span class="val" data-val="' + k + '">-</span> ' + c.unit + '</span>';
    $('channels').appendChild(d);
  }
  document.querySelectorAll('[data-chan]').forEach((cb) => cb.onchange = rebuildCharts);
  const first = document.querySelector('[data-chan]');
  if (first) { first.checked = true; rebuildCharts(); }
  const caps = setup.capabilities;
  const labels = Object.fromEntries((caps.all || []).map(([k, l]) => [k, l]));
  $('caps').innerHTML = caps.on.map((k) => '<div class="cap-on">&#10003; ' + (labels[k] || k) + '</div>').join('') +
    caps.next.map(([k, lab, miss]) => '<div class="cap-next">next: ' + lab + ' (' +
      (miss.length ? 'needs ' + miss.join(', ') : 'coming in a later windviz') + ')</div>').join('');
  $('notes').innerHTML = S.notes.map((n) => '<li>' + n + '</li>').join('');
}

// strip charts of the checked signals (simulated time on x; magnitudes from zero)
let charts = [];
function rebuildCharts() {
  $('charts').innerHTML = '';
  charts = [];
  document.querySelectorAll('[data-chan]:checked').forEach((cb) => {
    const c = document.createElement('canvas');
    c.className = 'chart'; c.width = 330 * devicePixelRatio; c.height = 120 * devicePixelRatio;
    c.style.width = '330px'; c.style.height = '120px';
    $('charts').appendChild(c);
    charts.push([cb.dataset.chan, c]);
  });
}
function drawCharts() {
  const win = parseFloat($('window').value);
  for (const [k, c] of charts) {
    const g = c.getContext('2d'), s = devicePixelRatio, W = c.width, H = c.height;
    const ch = setup.channels[k], h = hist[k] || [];
    g.setTransform(s, 0, 0, s, 0, 0);
    g.clearRect(0, 0, W, H);
    const w = W / s, hh = H / s, L = 46, B = 22, top = 16;
    const tEnd = h.length ? h[h.length - 1][0] : 0, t0 = Math.max(0, tEnd - win);
    const pts = h.filter((p) => p[0] >= t0 && p[1] !== null);
    let lo = 0, hi = 0;
    for (const p of pts) { lo = Math.min(lo, p[1]); hi = Math.max(hi, p[1]); }
    if (hi - lo < 1e-12) hi = lo + 1;
    hi += 0.05 * (hi - lo);
    const X = (t) => L + (w - L - 8) * (t - t0) / Math.max(win, 1e-9);
    const Y = (v) => top + (hh - top - B) * (1 - (v - lo) / (hi - lo));
    g.strokeStyle = '#99a4ae'; g.lineWidth = 1;
    g.beginPath(); g.moveTo(L, top); g.lineTo(L, hh - B); g.lineTo(w - 8, hh - B); g.stroke();
    g.fillStyle = '#34495e'; g.font = '11px Georgia';
    g.fillText(fmt(hi), 2, top + 4); g.fillText(fmt(lo), 2, hh - B);
    g.fillText(t0.toFixed(0) + ' s', L, hh - 6); g.fillText(tEnd.toFixed(0) + ' s', w - 40, hh - 6);
    g.font = '12px Georgia';
    const [a, b] = symbolParts(ch.sym);
    let x = L;
    g.fillText(ch.label + ' ', x, 12); x += g.measureText(ch.label + ' ').width;
    if (a) { g.font = 'italic 12px Georgia'; g.fillText(a, x, 12); x += g.measureText(a).width;
             if (b) { g.font = '9px Georgia'; g.fillText(b, x, 15); x += g.measureText(b).width + 2; } }
    g.font = '12px Georgia'; g.fillText(' [' + ch.unit + ']', x, 12);
    g.strokeStyle = '#1f5f99'; g.lineWidth = 1.5; g.beginPath();
    pts.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
    g.stroke();
  }
}

// ---------------------------------------------------------------------------
// 4. Start
// ---------------------------------------------------------------------------
Promise.all([fetch('/scene.json').then((r) => r.json()), fetch('/setup.json').then((r) => r.json())])
  .then(([sc, su]) => {
    S = sc; setup = su;
    resize();
    buildTurbine(sc);
    buildSidebar();
    const v = new URLSearchParams(location.search).get('view');   // e.g. /?view=hub
    if (v) setView(v);
    const es = new EventSource('/stream');
    es.onmessage = (e) => onFrame(JSON.parse(e.data));
    es.onerror = () => { $('status').textContent = 'lost the connection to Python (is windviz still running?)'; };
    animate();
  });
