// windviz farm view (level 12): the wind farm on a historical day of SCADA data, its wakes from YOUR module-X and module-Y
// functions (windviz.live.farm.FarmDay, windviz.live.homework.farm_data).  Map-centered layout (user,
// 2027-01-01): the hub-height wind field (or the farm in 3D) on the left, a panel of every turbine on the
// right, the day underneath with a draggable time cursor.
//   setup.farm  fixed: layout, grid, color scale, the day's farm power and the turbines x records maps
//   frames      state.farm: every turbine's heading, rotor speed, pitch, azimuth, model and SCADA power,
//               running and free flags; the wind field when the 10-minute record changes
import * as THREE from 'three';
import { OrbitControls } from '/static/OrbitControls.js';
// the one font of every canvas: Fira Sans, shipped with windviz (static/fonts; tabular digits)
const FONT = '"Fira Sans", system-ui, sans-serif';
const FONTS_READY = Promise.all(['400 16px', 'italic 400 16px', '700 16px'].map((f) => document.fonts.load(f + ' "Fira Sans"')))
  .catch(() => null);                          // a missing font falls back to the system's sans serif

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;
const heading = (phiDeg) => Math.atan2(-Math.cos(phiDeg * DEG), -Math.sin(phiDeg * DEG));   // as live.js
const hhmm = (h) => { const m = Math.floor(h * 60) % 1440; return String(Math.floor(m / 60)).padStart(2, '0') + ':' + String(m % 60).padStart(2, '0'); };
const post = (msg) => fetch('/control', { method: 'POST', body: JSON.stringify(msg) }).then((r) => r.json());
const wrap = (a) => ((a + 180) % 360 + 360) % 360 - 180;

// ---------------------------------------------------------------------------
// 1. Color table: viridis for wind speed (as the PyWake maps)
// ---------------------------------------------------------------------------
const VIRIDIS = [[68, 1, 84], [72, 40, 120], [62, 74, 137], [49, 104, 142], [38, 130, 142], [31, 158, 137],
                 [53, 183, 121], [109, 205, 89], [180, 222, 44], [253, 231, 37]];
function viridis(f) {
  f = Math.max(0, Math.min(1, f)) * (VIRIDIS.length - 1);
  const i = Math.min(Math.floor(f), VIRIDIS.length - 2), t = f - i, a = VIRIDIS[i], b = VIRIDIS[i + 1];
  return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])];
}
const rgb = (c) => 'rgb(' + Math.round(c[0]) + ',' + Math.round(c[1]) + ',' + Math.round(c[2]) + ')';

// ---------------------------------------------------------------------------
// 2. State
// ---------------------------------------------------------------------------
let S = null, F = null, last = null, field = null, viewMode = 'flow', flowGeom = null;
// the color scale of the field, fixed for the whole day (user 2027-01-02): 0 to the day's highest free
// wind, rounded up to 1 m/s (F.color_max), so a color means the same speed at every hour
let cmax = 10;
const sizeCanvas = (cv) => {
  const s = devicePixelRatio, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * s) || cv.height !== Math.round(H * s)) { cv.width = Math.round(W * s); cv.height = Math.round(H * s); }
  const g = cv.getContext('2d'); g.setTransform(s, 0, 0, s, 0, 0); g.clearRect(0, 0, W, H);
  return [g, W, H];
};

// ---------------------------------------------------------------------------
// 3. The flow map: the hub-height wind field of your wake model, the rotors at their headings
// ---------------------------------------------------------------------------
const fieldImg = document.createElement('canvas');
// the field at a time of day: the two records around it blended linearly, U = (1 - w) U_k + w U_k+1, so
// it changes smoothly rather than jumping every 10 minutes; a point missing in one record takes the other's
function blendField(h) {
  const t = F.t_h, nk = t.length;
  let k = 0;
  while (k + 1 < nk && t[k + 1] <= h) k++;
  const k1 = Math.min(k + 1, nk - 1), d = t[k1] - t[k];
  const w = d > 0 ? Math.max(0, Math.min(1, (h - t[k]) / d)) : 0;
  const A = F.fields[k], B = F.fields[k1];
  return A.map((row, i) => row.map((a, j) => {
    const b = B[i][j];
    return a === null ? b : b === null ? a : (1 - w) * a + w * b;
  }));
}
function paintField() {                       // the field as a small image, smoothed when drawn large
  if (!field) return;
  const n = F.n_grid;
  fieldImg.width = n; fieldImg.height = n;
  const g = fieldImg.getContext('2d'), im = g.createImageData(n, n);
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    const v = field[n - 1 - i][j];               // row 0 is the southern edge: flip to draw north up
    const c = v === null ? [40, 40, 40] : viridis(v / cmax), o = 4 * (i * n + j);
    im.data[o] = c[0]; im.data[o + 1] = c[1]; im.data[o + 2] = c[2]; im.data[o + 3] = 255;
  }
  g.putImageData(im, 0, 0);
}
function setScale() {
  cmax = Math.max(4, F.color_max);
}
// the map's short form of a stop reason (the full text is in the panel): no measured wind, the low-wind
// wait shortened, a long logged message cut to 20 characters
function shortReason(r) {
  if (!r) return '';
  r = r.replace(/ \(measured .*\)$/, '').replace('low wind, not restarted', 'low wind');
  return r.length > 20 ? r.slice(0, 19) + '\u2026' : r;
}
function drawFlow() {
  const [g, W, H] = sizeCanvas($('flow'));
  if (!F || !last) return;
  const s = last.state.farm, gx = F.grid.x_m, gy = F.grid.y_m;
  const x0 = gx[0], x1 = gx[gx.length - 1], y0 = gy[0], y1 = gy[gy.length - 1];
  const barW = 90, M = 16, avW = W - barW - 2 * M, avH = H - 2 * M;
  const k = Math.min(avW / (x1 - x0), avH / (y1 - y0));
  const ox = M + (avW - k * (x1 - x0)) / 2, oy = M + (avH - k * (y1 - y0)) / 2;
  const X = (x) => ox + (x - x0) * k, Y = (y) => oy + (y1 - y) * k;
  flowGeom = { X, Y };                           // for clicks on the map (select a turbine)
  g.imageSmoothingEnabled = true;
  g.drawImage(fieldImg, X(x0), Y(y1), k * (x1 - x0), k * (y1 - y0));
  // the rotors: a line across each rotor (perpendicular to where it faces), white when running
  const R = F.D_m / 2;
  for (let i = 0; i < F.x_m.length; i++) {
    const phi = s.nac[i] * DEG, cx = X(F.x_m[i]), cy = Y(F.y_m[i]);
    const dx = Math.cos(phi) * R * k, dy = Math.sin(phi) * R * k;   // along the rotor (screen: east right, north up)
    g.strokeStyle = s.run[i] ? '#ffffff' : '#9aa0a6'; g.lineWidth = 3;
    g.beginPath(); g.moveTo(cx - dx, cy - dy); g.lineTo(cx + dx, cy + dy); g.stroke();
    if (i === s.view) { g.strokeStyle = '#ffd54f'; g.lineWidth = 2; g.beginPath(); g.arc(cx, cy, R * k + 6, 0, 2 * Math.PI); g.stroke(); }
    // the turbine number: large, white with a dark outline so it reads on any color of the field
    // (gray when stopped, as its rotor line; the text box says so)
    const lab = String(F.names[i]), ly = cy - 8, why = shortReason(s.reason[i]);
    g.font = 'italic 16px ' + FONT;
    const wr = why ? g.measureText(why).width : 0;
    g.font = 'bold 26px ' + FONT;
    const flip = cx + R * k * 0.5 + 8 + Math.max(g.measureText(lab).width, wr) > ox + k * (x1 - x0) - 6;   // would run off the map
    const lx = flip ? cx - R * k * 0.5 - 8 : cx + R * k * 0.5 + 8;
    g.textAlign = flip ? 'right' : 'left'; g.lineJoin = 'round';
    g.strokeStyle = 'rgba(20,24,32,0.85)'; g.lineWidth = 5; g.strokeText(lab, lx, ly);
    g.fillStyle = s.run[i] ? '#ffffff' : '#9aa0a6'; g.fillText(lab, lx, ly);
    if (why) {                                   // why it is stopped (the farm's log, or the wind), short form
      g.font = 'italic 16px ' + FONT; g.lineWidth = 4; g.strokeText(why, lx, ly + 19);
      g.fillStyle = '#ffe08a'; g.fillText(why, lx, ly + 19);
    }
  }
  // the wind arrow (blowing FROM theta_w) and north
  const ax = ox + 50, ay = oy + 50, L = 30, th = (s.wd + 180) * DEG;
  const ex = Math.sin(th) * L, ey = -Math.cos(th) * L;
  g.strokeStyle = '#ffffff'; g.fillStyle = '#ffffff'; g.lineWidth = 3;
  g.beginPath(); g.moveTo(ax - ex, ay - ey); g.lineTo(ax + ex, ay + ey); g.stroke();
  const hd = Math.atan2(ey, ex);
  g.beginPath(); g.moveTo(ax + ex, ay + ey); g.lineTo(ax + ex - 11 * Math.cos(hd - 0.45), ay + ey - 11 * Math.sin(hd - 0.45));
  g.lineTo(ax + ex - 11 * Math.cos(hd + 0.45), ay + ey - 11 * Math.sin(hd + 0.45)); g.closePath(); g.fill();
  g.font = '13px ' + FONT; g.textAlign = 'center'; g.fillText('N', ox + 12, oy + 14);
  g.beginPath(); g.moveTo(ox + 12, oy + 18); g.lineTo(ox + 12, oy + 34); g.stroke();
  // the text box (as the PyWake movies)
  const lines = [hhmm(s.clock_h) + ' UTC   wind from ' + s.wd.toFixed(0) + '\u00b0, ' + s.U_free.toFixed(1) + ' m/s, TI ' + s.TI.toFixed(2),
                 'free-stream turbines: ' + F.names.filter((_, i) => s.free[i] && s.run[i]).join(' '),
                 'farm: your model ' + s.farm_model_MW.toFixed(2) + ' MW, SCADA ' + s.farm_scada_MW.toFixed(2) + ' MW' +
                 (s.wake_loss !== null ? ', wake loss ' + (100 * s.wake_loss).toFixed(1) + ' %' : '')];
  const nStop = s.run.filter((r) => !r).length;
  if (nStop) lines.push(nStop === s.run.length ? 'all turbines stopped: no free-stream turbine to set the wind, no field'
                                               : 'gray: stopped (' + nStop + '), casting no wake');
  const TB = 21, LH = 27;                        // the text box's font size and line height (px)
  g.font = TB + 'px ' + FONT; g.textAlign = 'left';
  const bw = Math.max(...lines.map((l) => g.measureText(l).width)) + 20;
  g.fillStyle = 'rgba(0,0,0,0.6)'; g.fillRect(ox + 8, oy + k * (y1 - y0) - 8 - LH * lines.length - 10, bw, LH * lines.length + 10);
  g.fillStyle = '#ffffff';
  lines.forEach((l, i) => g.fillText(l, ox + 18, oy + k * (y1 - y0) - 8 - LH * (lines.length - 1 - i) - 10));
  // the color bar (m/s), fixed for the day
  const bx = W - barW + 10, by0 = M + 20, by1 = H - M - 20;
  for (let i = 0; i <= 100; i++) { g.fillStyle = rgb(viridis(i / 100)); g.fillRect(bx, by1 - (by1 - by0) * i / 100 - 3, 18, 4); }
  g.fillStyle = '#e8eaed'; g.font = '12px ' + FONT; g.textAlign = 'left';
  const step = cmax > 16 ? 5 : cmax > 8 ? 2 : 1;
  for (let v = 0; v <= cmax + 1e-9; v += step) g.fillText(String(v), bx + 22, by1 - (by1 - by0) * v / cmax + 4);
  g.save(); g.translate(W - 8, (by0 + by1) / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center';
  g.fillText('hub-height wind speed U [m/s] (your ' + F.model + ' wakes; scale fixed for the day)', 0, 0); g.restore();
  // scale: 500 m
  const sb = 500 * k;
  g.strokeStyle = '#ffffff'; g.lineWidth = 2; g.beginPath(); g.moveTo(X(x1) - sb - 10, Y(y0) - 12); g.lineTo(X(x1) - 10, Y(y0) - 12); g.stroke();
  g.fillStyle = '#ffffff'; g.textAlign = 'center'; g.fillText('500 m', X(x1) - sb / 2 - 10, Y(y0) - 18);
}

// ---------------------------------------------------------------------------
// 4. The 3D farm: one copy of the turbine at each position, turned to its heading, its rotor turning
// ---------------------------------------------------------------------------
let R3 = null;
function geometry(m) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(m.v, 3));
  g.setIndex(m.f); g.computeVertexNormals();
  return g;
}
const material = (color) => new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide });
function textSprite(text, color, size) {
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const g = c.getContext('2d');
  g.font = 'bold 80px ' + FONT; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.lineWidth = 10; g.strokeStyle = 'rgba(255,255,255,0.9)'; g.strokeText(text, 64, 68); g.fillStyle = color; g.fillText(text, 64, 68);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthWrite: false }));
  sp.scale.set(size, size, 1);
  return sp;
}
function build3D() {
  const el = $('three'), m = S.meshes;
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(devicePixelRatio);
  el.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xcfe0ee);
  const xc = (Math.min(...F.x_m) + Math.max(...F.x_m)) / 2, yc = (Math.min(...F.y_m) + Math.max(...F.y_m)) / 2;
  const span = Math.max(Math.max(...F.x_m) - Math.min(...F.x_m), Math.max(...F.y_m) - Math.min(...F.y_m), 300);
  scene.fog = new THREE.Fog(0xcfe0ee, 3 * span, 9 * span);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a7f70, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 1.5); sun.position.set(-span, -span, 2 * span); scene.add(sun);
  const land = new THREE.Mesh(new THREE.PlaneGeometry(20 * span, 20 * span), material(0x7f9f6a)); scene.add(land);
  const camera = new THREE.PerspectiveCamera(35, 1, 1, 50 * span);
  camera.up.set(0, 0, 1);
  camera.position.set(0, -1.2 * span, 0.26 * span);           // from the south, looking north over the farm
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.05 * span, S.hub_height_m); controls.update();
  const geo = { tower: geometry(m.tower), nacelle: geometry(m.nacelle), hub: geometry(m.hub), blade: geometry(m.blade) };
  const mats = { tower: material(0xececea), nac: material(0xe2e4e6), hub: material(0xd6d9dc), blade: material(0xf7f7f2),
                 stopped: material(0xb0b4b8) };
  const T = [];
  F.x_m.forEach((x, i) => {
    const base = new THREE.Group(); base.position.set(x - xc, F.y_m[i] - yc, 0);
    base.add(new THREE.Mesh(geo.tower, mats.tower));
    const yaw = new THREE.Group(); base.add(yaw);
    yaw.add(new THREE.Mesh(geo.nacelle, mats.nac));
    const rotor = new THREE.Group(); rotor.position.set(...S.hub_center_m); rotor.rotation.y = S.tilt_deg * DEG; yaw.add(rotor);
    rotor.add(new THREE.Mesh(geo.hub, mats.hub));
    const spin = new THREE.Group(); rotor.add(spin);
    const pitch = [], blades = [];
    for (let b = 0; b < S.B; b++) {
      const az = new THREE.Group(); az.rotation.x = -2 * Math.PI * b / S.B;
      const cone = new THREE.Group(); cone.rotation.y = -S.cone_deg * DEG;
      const p = new THREE.Group(); const bm = new THREE.Mesh(geo.blade, mats.blade);
      p.add(bm); cone.add(p); az.add(cone); spin.add(az); pitch.push(p); blades.push(bm);
    }
    const lab = textSprite(String(F.names[i]), '#1f5f99', 1.2 * S.R_m);
    lab.position.set(0, 0, S.hub_height_m + 1.4 * S.R_m); base.add(lab);
    scene.add(base);
    T.push({ yaw, spin, pitch, blades });
  });
  R3 = { renderer, scene, camera, controls, T, mats };
}
function update3D() {
  if (!R3 || viewMode !== 'three' || !last) return;
  const s = last.state.farm, el = $('three');
  const W = el.clientWidth, H = el.clientHeight;
  const size = R3.renderer.getSize(new THREE.Vector2());
  if (size.x !== W || size.y !== H) { R3.renderer.setSize(W, H); R3.camera.aspect = W / Math.max(H, 1); R3.camera.updateProjectionMatrix(); }
  R3.T.forEach((t, i) => {
    t.yaw.rotation.z = heading(s.nac[i]);
    t.spin.rotation.x = (90 - s.psi[i]) * DEG;
    t.pitch.forEach((p) => { p.rotation.z = -s.pitch[i] * DEG; });
    const mat = s.run[i] ? R3.mats.blade : R3.mats.stopped;
    t.blades.forEach((b) => { if (b.material !== mat) b.material = mat; });
  });
  R3.controls.update();
  R3.renderer.render(R3.scene, R3.camera);
}

// ---------------------------------------------------------------------------
// 5. The farm panel: the totals, then a row per turbine (click: the chosen turbine)
// ---------------------------------------------------------------------------
function buildPanel() {
  $('title').textContent = F.farm + ', ' + F.date + ' (Senvion ' + F.turbine + ')';
  $('rows').innerHTML = '';
  F.names.forEach((n, i) => {
    const r = document.createElement('div'); r.className = 'row'; r.id = 'row' + i;
    r.innerHTML = '<div><b>' + n + '</b> <span class="st"></span></div><div class="bars"><div class="bar m"></div><div class="bar s"></div></div><div class="ye"></div><div class="why"></div>';
    r.onclick = () => post({ cmd: 'set', key: 'turbine', value: n });
    $('rows').appendChild(r);
  });
  $('note').innerHTML = 'bars: your <span class="mo">model</span> (red, upper) and the <span class="sc">SCADA</span> (blue, lower), 0 to rated (' + (F.rated_kW / 1000).toFixed(2) +
    ' MW); stopped turbines are left out of the farm totals.  Model: your farm_flow with your ' + F.model + ' wakes, ' + F.superposition +
    ' superposition' + (F.p_cos !== null ? ', yaw loss cos^p with p = ' + F.p_cos.toFixed(2) : '') +
    '.  A stopped turbine casts no wake.';
}
function updatePanel() {
  const s = last.state.farm;
  const nf = F.names.filter((_, i) => s.free[i] && s.run[i]).length, nr = s.run.reduce((a, b) => a + b, 0);
  $('totals').innerHTML = '<b>time</b> ' + hhmm(s.clock_h) + ' UTC &nbsp; <b>free wind</b> ' + s.U_free.toFixed(1) + ' m/s from ' +
    s.wd.toFixed(0) + '\u00b0 &nbsp; <b>TI</b> ' + s.TI.toFixed(2) + '<br><b>farm power:</b> <span class="mo">your model ' + s.farm_model_MW.toFixed(2) +
    ' MW</span>; <span class="sc">SCADA ' + s.farm_scada_MW.toFixed(2) + ' MW</span><br><b>wake loss</b> ' + (s.wake_loss !== null ? (100 * s.wake_loss).toFixed(1) + ' %' : 'n/a') +
    ' &nbsp; <b>running</b> ' + nr + ' of ' + F.names.length + ', <b>free stream</b> ' + nf;
  // the selected turbine (click a turbine on the map or a row below to choose another)
  const v = s.view, yawE = wrap(s.wd - s.nac[v]);
  $('selbox').innerHTML = '<div class="selh">turbine ' + F.names[v] + ' <span>(selected: click a turbine on the map or a row)</span></div>' +
    (s.reason[v] ? '<span class="whyb">stopped: ' + s.reason[v] + '</span><br>' : '') +
    (s.reason[v] ? '' : (!s.run[v] ? 'stopped, ' : s.free[v] ? 'in free stream, ' : 'waked, ')) + 'wind at the rotor ' + s.U_i[v].toFixed(1) + ' m/s<br>' +
    'rotor ' + s.rpm[v].toFixed(1) + ' rpm, pitch ' + s.pitch[v].toFixed(1) + '\u00b0, yaw error ' + (yawE >= 0 ? '+' : '') + yawE.toFixed(0) + '\u00b0<br>' +
    'power: <span class="mo">your model ' + s.P_model[v].toFixed(0) + ' kW</span>; <span class="sc">SCADA ' +
    (s.P_scada[v] === null ? 'n/a' : s.P_scada[v].toFixed(0) + ' kW') + '</span>';
  F.names.forEach((_, i) => {
    const r = $('row' + i);
    r.classList.toggle('sel', i === s.view);
    r.querySelector('.why').textContent = s.reason[i] ? 'stopped: ' + s.reason[i] : '';
    r.querySelector('.st').textContent = s.reason[i] ? '' : !s.run[i] ? 'stopped' : s.free[i] ? 'free' : 'waked';
    const fm = Math.max(0, Math.min(1, s.P_model[i] / F.rated_kW)), fs = s.P_scada[i] === null ? 0 : Math.max(0, Math.min(1, s.P_scada[i] / F.rated_kW));
    r.querySelector('.bar.m').style.width = (100 * fm).toFixed(1) + '%';
    r.querySelector('.bar.s').style.width = (100 * fs).toFixed(1) + '%';
    r.querySelector('.bar.m').style.opacity = s.run[i] ? 1 : 0.25;
    r.querySelector('.ye').textContent = s.run[i] ? (wrap(s.wd - s.nac[i]) >= 0 ? '+' : '') + wrap(s.wd - s.nac[i]).toFixed(0) + '\u00b0' : '';
  });
}

// ---------------------------------------------------------------------------
// 6. The day: farm power over 24 h (model and SCADA), a draggable time cursor
// ---------------------------------------------------------------------------
let dayGeom = null;
function drawDay() {
  const [g, W, H] = sizeCanvas($('dayc'));
  if (!F || !last) return;
  const s = last.state.farm, n = F.names.length;
  const L = 86, Rm = 34, T1 = 36, B1 = H - 34;
  const X = (h) => L + (W - L - Rm) * h / 24;
  dayGeom = { L, W, Rm };
  // farm power: your model (red line) and the SCADA (blue dots), the running turbines; stoppages shaded
  const top = n * F.rated_kW / 1000 * 1.05, Y = (p) => B1 - (B1 - T1) * Math.max(0, p) / top;
  F.t_h.forEach((h, k) => {
    const nr = F.run[k].reduce((a, b) => a + b, 0);
    if (nr < n) { g.fillStyle = 'rgba(160,160,160,' + (0.35 * (1 - nr / n)).toFixed(2) + ')'; g.fillRect(X(h), T1, X(1 / 6) - X(0) + 0.5, B1 - T1); }
  });
  g.strokeStyle = '#99a4ae'; g.lineWidth = 1; g.strokeRect(L, T1, W - L - Rm, B1 - T1);
  g.fillStyle = '#6b7782'; g.font = '17px ' + FONT; g.textAlign = 'right';
  for (let p = 0; p <= top; p += top > 20 ? 10 : 5) { g.fillText(String(p), L - 6, Y(p) + 6); g.strokeStyle = '#eceff2'; g.beginPath(); g.moveTo(L, Y(p)); g.lineTo(W - Rm, Y(p)); g.stroke(); }
  g.save(); g.translate(20, (T1 + B1) / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.font = '18px ' + FONT; g.fillText('farm power P [MW]', 0, 0); g.restore();
  g.textAlign = 'center'; g.font = '17px ' + FONT;
  for (let h = 0; h <= 24; h += 2) g.fillText(h + ':00', X(h), B1 + 22);
  g.strokeStyle = '#c0392b'; g.lineWidth = 2.5; g.beginPath();
  F.t_h.forEach((h, k) => (k ? g.lineTo(X(h), Y(F.farm_model_MW[k])) : g.moveTo(X(h), Y(F.farm_model_MW[k]))));
  g.stroke();
  g.fillStyle = '#2471a3';
  F.t_h.forEach((h, k) => { g.beginPath(); g.arc(X(h), Y(F.farm_scada_MW[k]), 3, 0, 2 * Math.PI); g.fill(); });
  // legend, above the plot (the data reach the top of the plot at rated)
  g.textAlign = 'left'; g.font = '18px ' + FONT;
  g.strokeStyle = '#c0392b'; g.lineWidth = 2.5; g.beginPath(); g.moveTo(L + 12, T1 - 14); g.lineTo(L + 40, T1 - 14); g.stroke();
  g.fillStyle = '#1d2733'; g.fillText('your model', L + 46, T1 - 8);
  g.fillStyle = '#2471a3'; g.beginPath(); g.arc(L + 160, T1 - 14, 4, 0, 2 * Math.PI); g.fill();
  g.fillStyle = '#1d2733'; g.fillText('SCADA', L + 170, T1 - 8);
  g.fillStyle = 'rgba(160,160,160,0.35)'; g.fillRect(L + 250, T1 - 24, 22, 18);
  g.fillStyle = '#1d2733'; g.fillText('turbines stopped (darker: more of them)', L + 278, T1 - 8);
  // the cursor at the time now
  g.strokeStyle = '#1d2733'; g.lineWidth = 2; g.beginPath(); g.moveTo(X(s.clock_h), T1); g.lineTo(X(s.clock_h), B1); g.stroke();
}
// a click on the flow map selects the nearest turbine (within 40 px of its hub)
function turbineAt(ev) {
  if (!flowGeom || !F) return -1;
  const r = $('flow').getBoundingClientRect(), mx = ev.clientX - r.left, my = ev.clientY - r.top;
  let best = -1, bd = 40;
  F.x_m.forEach((x, i) => { const d = Math.hypot(flowGeom.X(x) - mx, flowGeom.Y(F.y_m[i]) - my); if (d < bd) { bd = d; best = i; } });
  return best;
}
$('flow').addEventListener('click', (e) => { const i = turbineAt(e); if (i >= 0) post({ cmd: 'set', key: 'turbine', value: F.names[i] }); });
$('flow').addEventListener('mousemove', (e) => { $('flow').style.cursor = turbineAt(e) >= 0 ? 'pointer' : 'default'; });
let dragging = false;
function dragTo(ev) {
  if (!dayGeom) return;
  const r = $('dayc').getBoundingClientRect(), x = ev.clientX - r.left;
  const h = Math.max(0, Math.min(23.99, 24 * (x - dayGeom.L) / (dayGeom.W - dayGeom.L - dayGeom.Rm)));
  post({ cmd: 'set', key: 'clock', value: h });
}
$('dayc').addEventListener('pointerdown', (e) => { dragging = true; $('dayc').setPointerCapture(e.pointerId); dragTo(e); });
$('dayc').addEventListener('pointermove', (e) => { if (dragging) dragTo(e); });
$('dayc').addEventListener('pointerup', () => { dragging = false; });

// ---------------------------------------------------------------------------
// 7. Controls, frames, start
// ---------------------------------------------------------------------------
document.querySelectorAll('#viewsel button').forEach((b) => b.onclick = () => {
  viewMode = b.dataset.v;
  document.querySelectorAll('#viewsel button').forEach((x) => x.classList.toggle('on', x === b));
  $('flow').hidden = viewMode !== 'flow'; $('three').hidden = viewMode !== 'three';
  if (viewMode === 'three' && !R3) build3D();
});
$('play').onclick = () => post({ cmd: last && last.paused ? 'play' : 'pause' });
$('rate').oninput = (e) => { $('ratev').textContent = e.target.value + ' min/s'; post({ cmd: 'set', key: 'rate', value: parseFloat(e.target.value) }); };

function onFrame(f) {
  last = f;
  const s = f.state.farm;
  if (!s) return;
  $('play').textContent = f.paused ? 'Play' : 'Pause';
  $('clock').textContent = hhmm(s.clock_h) + ' UTC, the day at ' + Math.round(s.rate * 60 * f.speed) + ' x real time';
  if (document.activeElement !== $('rate')) { $('rate').value = s.rate; $('ratev').textContent = s.rate + ' min/s'; }
  updatePanel();
}
function animate() {
  requestAnimationFrame(animate);
  if (!last) return;
  if (viewMode === 'flow') { field = blendField(last.state.farm.clock_h); paintField(); drawFlow(); } else update3D();
  drawDay();
}
Promise.all([fetch('/scene.json').then((r) => r.json()), fetch('/setup.json').then((r) => r.json()), FONTS_READY])
  .then(([sc, su]) => {
    S = sc; F = su.farm;
    field = F.field0; setScale(); paintField();
    buildPanel();
    if (new URLSearchParams(location.search).get('view') === '3d') document.querySelector('#viewsel button[data-v="three"]').click();
    const es = new EventSource('/stream');
    es.onmessage = (e) => onFrame(JSON.parse(e.data));
    es.onerror = () => { $('clock').textContent = 'lost the connection to Python (is windviz still running?)'; };
    animate();
  });
