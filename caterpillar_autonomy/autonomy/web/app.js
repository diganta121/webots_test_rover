// Caterpillar rover dashboard. Plain JavaScript, no libraries. Served by autonomy/dashboard.py.
const $ = id => document.getElementById(id);
let S = {}, W = null, dragging = null, built = false, TAB = 'dash';
const post = (u, b) => fetch(u, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(b || {})}).then(r => r.json()).catch(() => ({}));
const getj = u => fetch(u).then(r => r.json());
const cmd = (name, arg) => post('/api/cmd', {name, arg});
const world = a => post('/api/cmd', {name: 'world', arg: a});
const conn = (kind, spec) => post('/api/cmd', {name: 'connect', arg: {kind, spec}});
// a refused / failed request is shown (it used to be silent: "the auto self test does nothing")
const stPost = (action, step, value) => post('/api/selftest', {action, step, value, turn: !$('stTurn') || $('stTurn').checked}).then(r => { stShowRefusal(r, action); return r; });
function stShowRefusal(r, action) {
  if (!r || !Object.keys(r).length) alert('Self-test: the server did not answer (' + action + ').');
  else if (r.ok === false && r.msg) alert('Self-test ' + action + ' not started: ' + r.msg);
  else if (r.error) alert('Self-test ' + action + ': ' + r.error);
}
const fmt = (v, d = 2) => v == null ? '-' : (typeof v === 'number' ? v.toFixed(d) : v);
const kvRows = rows => rows.map(r => `<b>${r[0]}</b><span>${r[1]}</span>`).join('');
const setParamText = (path, value) => post('/api/param', {path, value});
function chip(el, txt, cls) { el.textContent = txt; el.className = 'chip ' + (cls || ''); }
function openST() { $('st').classList.add('open'); stNeedScroll = true; }
function closeST() { $('st').classList.remove('open'); }
function setTour() { cmd('set_tour', $('tour').value); }
function addTask() { const n = $('newTask').value.trim(); if (n && W) world({op: 'set_task', name: n, x: W.W / 2, y: W.H / 2, heading_deg: 0}); }
$('mode').onchange = e => cmd('set_mode', e.target.value);
$('stage').onchange = e => cmd('set_stage', parseInt(e.target.value));

// ---------------------------------------------------------------- tabs
const TABS = [['dash', 'Dashboard'], ['beh', 'Behaviour'], ['setup', 'Setup'], ['sens', 'Sensors & graphs'], ['vis', 'Vision / SLAM'], ['tools', 'Tools'], ['conn', 'Connections'], ['arm', 'Arm'], ['ai', 'AI'], ['runs', 'Runs'], ['log', 'Log']];
$('tabs').innerHTML = TABS.map(t => `<button data-t="${t[0]}" class="${t[0] == 'dash' ? 'on' : ''}">${t[1]}</button>`).join('');
function showTab(t) {
  TAB = t;
  document.querySelectorAll('.tab').forEach(x => x.classList.toggle('on', x.id === 'tab-' + t));
  document.querySelectorAll('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.t === t));
  if (t === 'conn') loadPorts();
  if (t === 'vis') $('vid2').src = '/video';
  if (t === 'sens') loadSigNames();
  if (t === 'beh' && window.B) B.poll();
  if (t === 'log') renderLog();
  if (t === 'runs' && !R.names) R.list();
  if (t === 'arm' && window.ARM) ARM.open();
  if (t === 'ai' && typeof AI !== 'undefined') AI.open();   // `const AI` in ai.js is a global binding but NOT window.AI
}
$('tabs').onclick = e => { if (e.target.dataset.t) showTab(e.target.dataset.t); };

// ---------------------------------------------------------------- hold-to-drive
let drv = null;
document.querySelectorAll('.pad button').forEach(b => {
  const go = () => { const v = +b.dataset.v, w = +b.dataset.w; if (!v && !w) { cmd('drive', {v: 0, w: 0, sec: 0.05}); return; }
    cmd('drive', {v, w, sec: 0.35}); drv = setInterval(() => cmd('drive', {v, w, sec: 0.35}), 200); };
  const end = () => { if (drv) { clearInterval(drv); drv = null; cmd('drive', {v: 0, w: 0, sec: 0.05}); } };
  b.addEventListener('mousedown', go); b.addEventListener('touchstart', e => { e.preventDefault(); go(); });
  ['mouseup', 'mouseleave', 'touchend', 'touchcancel'].forEach(ev => b.addEventListener(ev, end));
});

function buildOnce(s) {
  if (built) return; built = true;
  $('stage').innerHTML = s.stage_names.map((n, i) => `<option value="${i}">${n}</option>`).join('');
  $('vid').src = '/video';
  const groups = {}; s.params.forEach(p => (groups[p.group] = groups[p.group] || []).push(p));
  $('params').innerHTML = Object.entries(groups).map(([g, ps]) => `<div class="grp">${g}</div>` + ps.map(p => `
    <div class="sl"><label><span>${p.label}</span><b id="v_${p.path}">${p.value}</b></label>
    <input type="range" id="r_${p.path}" min="${p.min}" max="${p.max}" step="${p.step}" value="${p.value}">${p.hint ? `<small>${p.hint}</small>` : ''}</div>`).join('')).join('');
  s.params.forEach(p => { const r = $('r_' + p.path); r.oninput = () => { dragging = p.path; $('v_' + p.path).textContent = r.value; };
    r.onchange = () => { post('/api/param', {path: p.path, value: parseFloat(r.value)}); dragging = null; }; });
  const yc = $('r_yolo.conf'); yc.value = s.yolo_conf; $('v_yolo.conf').textContent = s.yolo_conf; yc.oninput = () => { dragging = 'yolo.conf'; $('v_yolo.conf').textContent = yc.value; };
  yc.onchange = () => { post('/api/param', {path: 'yolo.conf', value: +yc.value}); dragging = null; };
  $('yoloModel').value = s.yolo_model || '';
  $('patName').innerHTML = s.pattern.patterns.map(p => `<option>${p}</option>`).join('');
  $('capId').innerHTML = [0, 1, 2, 3, 4, 5, 6, 7].map(i => `<option>${i}</option>`).join('');
}

// ================================================================ MAP (dashboard + setup)
const LAY = {grid: true, scan: true, trail: true, slam: false, crumbs: false, learned: true, sigma: true, seen: false, tags: true, wp: true};
document.querySelectorAll('[data-layer]').forEach(c => c.onchange = () => { LAY[c.dataset.layer] = c.checked; });
const ED = {tool: 'select', sel: null, drag: null, moved: false};
const TOOLS = [['select', 'Select / drag'], ['rock', '+ Rock'], ['crater', '+ Crater'], ['marker', '+ Tag'], ['wp', '+ Waypoint'], ['dig', 'Set dig point'], ['dump', 'Set dump point'], ['delete', 'Delete']];
$('toolbar').innerHTML = TOOLS.map(t => `<button data-tool="${t[0]}" class="${t[0] == 'select' ? 'sel' : ''}">${t[1]}</button>`).join('');
$('toolbar').onclick = e => { const t = e.target.dataset.tool; if (!t) return; ED.tool = t;
  document.querySelectorAll('#toolbar button').forEach(b => b.classList.toggle('sel', b.dataset.tool === t)); };
function mapGeom(cv) {
  const r = cv.getBoundingClientRect(); const w = Math.max(300, Math.floor(r.width)), m = 14;
  if (cv.width !== w) cv.width = w;
  const sc = Math.min((cv.width - 2 * m) / W.W, (cv.height - 2 * m) / W.H);
  return {sc, m, px: (x, y) => [m + x * sc, m + y * sc]};
}
function drawMap(cv) {
  if (!W) return;
  const {sc, px} = mapGeom(cv), c = cv.getContext('2d');
  c.clearRect(0, 0, cv.width, cv.height); c.fillStyle = '#10151b'; c.fillRect(0, 0, cv.width, cv.height); c.lineWidth = 1;
  for (const z of Object.values(W.zones)) { const [a, b] = px(z.x, z.y); c.fillStyle = z.color + '33'; c.fillRect(a, b, z.w * sc, z.h * sc);
    c.strokeStyle = z.color + 'aa'; c.setLineDash([6, 4]); c.strokeRect(a, b, z.w * sc, z.h * sc); c.setLineDash([]);
    c.fillStyle = '#9aa7b6'; c.font = '11px system-ui'; c.fillText(z.label, a + 4, b + 13); }
  {const [a, b] = px(0, 0); c.strokeStyle = '#5a6675'; c.lineWidth = 2; c.strokeRect(a, b, W.W * sc, W.H * sc); c.lineWidth = 1;}
  if (W.berm.w > 0) {const bm = W.berm; const [x0, y0] = px(bm.x - bm.w / 2, bm.y - bm.h / 2); c.strokeStyle = '#e57373'; c.strokeRect(x0, y0, bm.w * sc, bm.h * sc); c.fillStyle = '#e57373'; c.fillText('berm', x0 + 3, y0 + 12);}
  if (LAY.seen && W.seen) { const s2 = Math.max(1, W.seen.res * sc); c.fillStyle = '#2e7d3240';
    for (const p of W.seen.cells) { const q = px(p[0], p[1]); c.fillRect(q[0] - s2 / 2, q[1] - s2 / 2, s2, s2); } }
  if (LAY.grid && W.grid) { c.fillStyle = '#7b7bee'; for (const p of W.grid) { const q = px(p[0], p[1]); c.fillRect(q[0] - 1, q[1] - 1, 2.5, 2.5); } }
  if (W.blind) { c.fillStyle = '#d98c2a99'; for (const p of W.blind) { const q = px(p[0], p[1]); c.fillRect(q[0] - 1, q[1] - 1, 2.5, 2.5); } }
  for (const o of W.obstacles) { const [x, y] = px(o.x, o.y); c.beginPath(); c.arc(x, y, Math.max(3, o.r * sc), 0, 7);
    c.fillStyle = o.kind == 'rock' ? '#8a8f98' : '#3b2a1a'; c.fill(); c.strokeStyle = o.kind == 'rock' ? '#c9ced6' : '#d98c2a';
    c.setLineDash(o.kind == 'crater' ? [4, 3] : []); c.stroke(); c.setLineDash([]);
    if (ED.sel && ED.sel[0] == 'obs' && ED.sel[1] == o.uid) { c.strokeStyle = '#4da3ff'; c.lineWidth = 2; c.beginPath(); c.arc(x, y, Math.max(3, o.r * sc) + 4, 0, 7); c.stroke(); c.lineWidth = 1; } }
  if (LAY.learned && W.learned) for (const o of W.learned) { const [x, y] = px(o.x, o.y); c.beginPath(); c.arc(x, y, Math.max(3, o.r * sc), 0, 7);
    c.strokeStyle = o.kind == 'rock' ? '#ffd54f' : '#ff8a65'; c.stroke(); c.fillStyle = c.strokeStyle; c.fillText(o.kind[0] + o.hits, x + 4, y - 4); }
  if (LAY.trail && W.trail && W.trail.length > 1) { c.strokeStyle = '#4a7aa0'; c.beginPath(); W.trail.forEach((p, i) => { const q = px(p[0], p[1]); i ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1]); }); c.stroke(); }
  if (LAY.slam && W.slam_path) { c.fillStyle = '#ffe082'; for (const p of W.slam_path) { const q = px(p[0], p[1]); c.fillRect(q[0] - 2, q[1] - 2, 4, 4); } }
  if (LAY.crumbs && W.crumbs) { c.fillStyle = '#80cbc4'; for (const p of W.crumbs) { const q = px(p[0], p[1]); c.fillRect(q[0] - 1, q[1] - 1, 3, 3); } }
  if (LAY.tags && W.markers_learned) for (const m of W.markers_learned) {      // remembered tag (real position) + good viewpoints
    const [x, y] = px(m.x, m.y), r = m.facing_deg * Math.PI / 180; c.strokeStyle = m.confirmed ? '#00e5ff' : '#00e5ff77'; c.lineWidth = 2;
    c.strokeRect(x - 6, y - 6, 12, 12); c.beginPath(); c.moveTo(x, y); c.lineTo(x + Math.cos(r) * 0.5 * sc, y + Math.sin(r) * 0.5 * sc); c.stroke(); c.lineWidth = 1;
    c.fillStyle = '#00e5ff'; c.font = '11px system-ui'; c.fillText(`R${m.id} x${m.n}`, x + 8, y + 14);
    for (const v of m.views) { const q = px(v[0], v[1]); c.beginPath(); c.arc(q[0], q[1], 3, 0, 7); c.fill(); } }
  if (W.search_spots) { c.strokeStyle = '#ffca28'; for (const p of W.search_spots) { const q = px(p[0], p[1]); c.beginPath(); c.arc(q[0], q[1], 5, 0, 7); c.stroke(); } }
  if (W.search_goal) { const q = px(W.search_goal.x, W.search_goal.y); c.strokeStyle = '#ffca28'; c.lineWidth = 2; c.beginPath(); c.arc(q[0], q[1], 9, 0, 7); c.stroke();
    c.lineWidth = 1; c.fillStyle = '#ffca28'; c.fillText(W.search_goal.kind || 'spot', q[0] + 10, q[1] - 6); }
  if (LAY.scan && W.scan) { c.fillStyle = '#3ecf8e'; for (const p of W.scan) { const q = px(p[0], p[1]); c.fillRect(q[0] - 1, q[1] - 1, 2, 2); } }
  const arrow = (x, y, deg, len, col, w) => { const r = deg * Math.PI / 180, [x0, y0] = px(x, y), [x1, y1] = px(x + Math.cos(r) * len, y + Math.sin(r) * len);
    c.strokeStyle = col; c.lineWidth = w || 2; c.beginPath(); c.moveTo(x0, y0); c.lineTo(x1, y1); c.stroke(); c.lineWidth = 1; return [x1, y1]; };
  for (const [id, m] of Object.entries(W.markers)) { const [x, y] = px(m.x, m.y); const sel = ED.sel && ED.sel[0] == 'marker' && ED.sel[1] == id;
    if (LAY.sigma) { c.beginPath(); c.arc(x, y, Math.max(2, m.sigma_m * sc), 0, 7); c.strokeStyle = '#ffb30066'; c.stroke(); }
    const tip = arrow(m.x, m.y, m.facing_deg, 0.5, '#ffb300', sel ? 3 : 2); c.fillStyle = '#ffb300'; c.fillRect(x - 5, y - 5, 10, 10);
    c.beginPath(); c.arc(tip[0], tip[1], 4, 0, 7); c.fill(); c.fillStyle = '#fff'; c.font = 'bold 12px system-ui'; c.fillText('T' + id, x + 7, y - 7);
    if (sel) { c.strokeStyle = '#4da3ff'; c.strokeRect(x - 8, y - 8, 16, 16); } }
  for (const [n, t] of Object.entries(W.tasks)) { const [x, y] = px(t.x, t.y); c.strokeStyle = '#ab47bc'; c.beginPath(); c.moveTo(x - 6, y); c.lineTo(x + 6, y); c.moveTo(x, y - 6); c.lineTo(x, y + 6); c.stroke();
    arrow(t.x, t.y, t.heading_deg, 0.35, '#ab47bc', 2); c.fillStyle = '#ce93d8'; c.font = '11px system-ui'; c.fillText(n, x + 7, y + 14);
    if (ED.sel && ED.sel[0] == 'task' && ED.sel[1] == n) { c.strokeStyle = '#4da3ff'; c.strokeRect(x - 8, y - 8, 16, 16); } }
  if (LAY.wp && W.waypoints) drawWaypoints(c, px, sc);
  {const s = W.start; const [x, y] = px(s.x, s.y); if (LAY.sigma) { c.beginPath(); c.arc(x, y, Math.max(3, s.sigma_m * sc), 0, 7); c.strokeStyle = '#66bb6a88'; c.stroke(); }
    arrow(s.x, s.y, s.heading_deg, 0.45, '#66bb6a', 3); c.beginPath(); c.arc(x, y, 7, 0, 7); c.fillStyle = '#66bb6a'; c.fill(); c.fillStyle = '#fff'; c.fillText('start', x + 9, y - 6);
    if (ED.sel && ED.sel[0] == 'start') { c.strokeStyle = '#4da3ff'; c.strokeRect(x - 10, y - 10, 20, 20); } }
  for (const [n, p] of Object.entries(W.zone_points || {})) { const [x, y] = px(p.x, p.y); c.strokeStyle = c.fillStyle = n == 'dig' ? '#ffee58' : '#ef5350';
    c.beginPath(); c.moveTo(x, y - 8); c.lineTo(x + 8, y); c.lineTo(x, y + 8); c.lineTo(x - 8, y); c.closePath(); c.stroke(); c.font = '11px system-ui'; c.fillText(n, x + 10, y + 4); }
  if (W.target) { const [x, y] = px(W.target.x, W.target.y); c.strokeStyle = '#ff7043'; c.lineWidth = 2; c.beginPath(); c.arc(x, y, 8, 0, 7); c.moveTo(x - 12, y); c.lineTo(x + 12, y); c.moveTo(x, y - 12); c.lineTo(x, y + 12); c.stroke(); c.lineWidth = 1; }
  if (W.truth) { const [x, y] = px(W.truth.x, W.truth.y); c.strokeStyle = '#fff'; c.lineWidth = 2; c.beginPath(); c.moveTo(x - 6, y - 6); c.lineTo(x + 6, y + 6); c.moveTo(x + 6, y - 6); c.lineTo(x - 6, y + 6); c.stroke(); c.lineWidth = 1; }
  if (W.robot) { const r = W.robot, [x, y] = px(r.x, r.y); if (LAY.sigma && r.std) { c.beginPath(); c.arc(x, y, Math.max(4, r.std * sc), 0, 7); c.strokeStyle = '#4dd0e166'; c.stroke(); }
    arrow(r.x, r.y, r.heading_deg, 0.4, '#4dd0e1', 3); c.beginPath(); c.arc(x, y, 6, 0, 7); c.fillStyle = '#4dd0e1'; c.fill(); }
}
function hit(mx, my) {
  const {px, sc} = mapGeom($('mapSetup')), d = (x, y) => Math.hypot(mx - px(x, y)[0], my - px(x, y)[1]);
  const tipHit = (x, y, deg, len) => { const r = deg * Math.PI / 180, q = px(x + Math.cos(r) * len, y + Math.sin(r) * len); return Math.hypot(mx - q[0], my - q[1]) < 9; };
  for (const [id, m] of Object.entries(W.markers)) { if (tipHit(m.x, m.y, m.facing_deg, 0.5)) return ['marker', id, 'rot']; if (d(m.x, m.y) < 12) return ['marker', id, 'pos']; }
  const s = W.start; if (tipHit(s.x, s.y, s.heading_deg, 0.45)) return ['start', 's', 'rot']; if (d(s.x, s.y) < 14) return ['start', 's', 'pos'];
  for (const [n, t] of Object.entries(W.tasks)) { if (tipHit(t.x, t.y, t.heading_deg, 0.35)) return ['task', n, 'rot']; if (d(t.x, t.y) < 12) return ['task', n, 'pos']; }
  for (const [n, w] of Object.entries(W.waypoints || {})) { if (w.heading_deg != null && tipHit(w.x, w.y, w.heading_deg, 0.35)) return ['wp', n, 'rot']; if (d(w.x, w.y) < 11) return ['wp', n, 'pos']; }
  for (const o of W.obstacles) if (d(o.x, o.y) < Math.max(10, o.r * sc + 3)) return ['obs', o.uid, 'pos'];
  return null;
}
function toWorld(mx, my) { const g = mapGeom($('mapSetup')); return [(mx - g.m) / g.sc, (my - g.m) / g.sc]; }
const msc = $('mapSetup');
function evPos(e) { const r = msc.getBoundingClientRect(); return [(e.clientX - r.left) * (msc.width / r.width), (e.clientY - r.top) * (msc.height / r.height)]; }
msc.addEventListener('mousedown', e => {
  if (!W) return; const [mx, my] = evPos(e), [wx, wy] = toWorld(mx, my), h = hit(mx, my);
  if (ED.tool === 'rock' || ED.tool === 'crater') { world({op: 'add_obstacle', kind: ED.tool, x: wx, y: wy}); return; }
  if (ED.tool === 'marker') { const id = prompt('Tag ID to add / move here?', '3'); if (id !== null && id !== '') world({op: 'set_marker', id: +id, x: wx, y: wy, facing_deg: 0}); return; }
  if (ED.tool === 'wp') { world({op: 'add_waypoint', x: wx, y: wy}); return; }
  if (ED.tool === 'dig' || ED.tool === 'dump') { setZonePoint({which: ED.tool, x: wx, y: wy}); return; }
  if (ED.tool === 'delete' && h) { if (h[0] === 'obs') world({op: 'del_obstacle', uid: h[1]}); else if (h[0] === 'marker') world({op: 'del_marker', id: +h[1]}); else if (h[0] === 'wp') world({op: 'del_waypoint', name: h[1]}); return; }
  ED.sel = h ? [h[0], h[1]] : null; ED.drag = h; ED.moved = false; showSel();
});
window.addEventListener('mousemove', e => {
  if (!ED.drag || !W) return; const [mx, my] = evPos(e), [wx, wy] = toWorld(mx, my), [t, id, part] = ED.drag;
  const cx = Math.min(Math.max(wx, 0), W.W), cy = Math.min(Math.max(wy, 0), W.H);
  const rot = o => Math.round(Math.atan2(wy - o.y, wx - o.x) * 180 / Math.PI);
  if (t === 'marker') { const m = W.markers[id]; if (part === 'rot') m.facing_deg = rot(m); else { m.x = cx; m.y = cy; } }
  else if (t === 'start') { const s = W.start; if (part === 'rot') s.heading_deg = rot(s); else { s.x = cx; s.y = cy; } }
  else if (t === 'task') { const k = W.tasks[id]; if (part === 'rot') k.heading_deg = rot(k); else { k.x = cx; k.y = cy; } }
  else if (t === 'obs') { const o = W.obstacles.find(o => o.uid == id); o.x = cx; o.y = cy; }
  else if (t === 'wp') { const k = W.waypoints[id]; if (part === 'rot') k.heading_deg = rot(k); else { k.x = cx; k.y = cy; } }
  ED.moved = true; drawMap(msc);
});
window.addEventListener('mouseup', () => {
  if (!ED.drag || !ED.moved) { ED.drag = null; return; }
  const [t, id] = ED.drag; ED.drag = null; ED.moved = false;
  if (t === 'marker') { const m = W.markers[id]; world({op: 'set_marker', id: +id, x: m.x, y: m.y, facing_deg: m.facing_deg}); }
  else if (t === 'start') { const s = W.start; world({op: 'set_start', x: s.x, y: s.y, heading_deg: s.heading_deg}); }
  else if (t === 'task') { const k = W.tasks[id]; world({op: 'set_task', name: id, x: k.x, y: k.y, heading_deg: k.heading_deg}); }
  else if (t === 'obs') { const o = W.obstacles.find(o => o.uid == id); world({op: 'move_obstacle', uid: id, x: o.x, y: o.y}); }
  else if (t === 'wp') { const k = W.waypoints[id]; world({op: 'set_waypoint', name: id, x: k.x, y: k.y, heading_deg: k.heading_deg}); }
  setTimeout(showSel, 200);
});
document.addEventListener('keydown', e => {
  if (e.key === 'Delete' && ED.sel && TAB === 'setup' && document.activeElement.tagName !== 'INPUT') {
    if (ED.sel[0] === 'obs') world({op: 'del_obstacle', uid: ED.sel[1]}); else if (ED.sel[0] === 'marker') world({op: 'del_marker', id: +ED.sel[1]}); else if (ED.sel[0] === 'wp') world({op: 'del_waypoint', name: ED.sel[1]}); ED.sel = null; }
});
function showSel() {
  if (!W || !ED.sel) { $('selBox').innerHTML = 'Click an item on the map. Drag the square/dot to move it and the arrow tip to rotate it.'; return; }
  const [t, id] = ED.sel; let h = '';
  const inp = (k, v, st) => `<label class="small">${k}</label><input id="f_${k}" type="number" step="${st || 0.01}" value="${(+v).toFixed(3)}" style="width:86px">`;
  if (t === 'marker') { const m = W.markers[id]; if (!m) return; h = `<b>Tag ${id}</b><div class="row">${inp('x', m.x)}${inp('y', m.y)}${inp('facing', m.facing_deg, 1)}</div><div class="row">${inp('sigma', m.sigma_m)}${inp('z', m.center_z)}${inp('size', m.size_m)}</div>
    <div class="small">x, y in metres from the top-left corner (y down). facing = where the tag points (0 = right, 90 = down). sigma = how far the real tag may be from here.</div><button class="acc" onclick="selApply()">Apply</button> <button onclick="world({op:'del_marker',id:${id}})">Delete</button>`; }
  else if (t === 'start') { const s = W.start; h = `<b>Start pose</b><div class="row">${inp('x', s.x)}${inp('y', s.y)}${inp('facing', s.heading_deg, 1)}</div><div class="row">${inp('sigma', s.sigma_m)}${inp('sigdeg', s.sigma_deg, 1)}</div><div class="small">The pose filter starts here with this uncertainty (m / deg).</div><button class="acc" onclick="selApply()">Apply</button>`; }
  else if (t === 'task') { const k = W.tasks[id]; if (!k) return; h = `<b>Task point ${id}</b><div class="row">${inp('x', k.x)}${inp('y', k.y)}${inp('facing', k.heading_deg, 1)}</div><div class="small">Use as p:${id} in the tour or roles.</div><button class="acc" onclick="selApply()">Apply</button>`; }
  else if (t === 'wp') { const w = (W.waypoints || {})[id]; if (!w) return;
    h = `<b>Waypoint ${id}</b><div class="row"><label class="small">name</label><input id="f_wname" type="text" size="8" value="${id}">${inp('x', w.x)}${inp('y', w.y)}</div>
      <div class="row"><label class="small">heading (blank = any)</label><input id="f_wh" type="number" step="1" value="${w.heading_deg == null ? '' : Math.round(w.heading_deg)}" style="width:70px">${inp('tol', w.tol_m)}
      <label class="small"><input id="f_wpass" type="checkbox" ${w.pass_through ? 'checked' : ''}> pass-through (do not stop)</label></div>
      <div class="small">x, y in metres from the top-left corner (y down). Pass-through: the rover switches to the next waypoint when within the tolerance or past it.</div>
      <button class="acc" onclick="selApply()">Apply</button> <button onclick="routeAddSel()">Add to route</button> <button onclick="world({op:'del_waypoint',name:'${id}'})">Delete</button>`; }
  else if (t === 'obs') { const o = W.obstacles.find(o => o.uid == id); if (!o) return; h = `<b>${o.kind} #${id}</b><div class="row">${inp('x', o.x)}${inp('y', o.y)}${inp('r', o.r)}</div><button class="acc" onclick="selApply()">Apply</button> <button onclick="world({op:'del_obstacle',uid:${id}})">Delete</button>`; }
  $('selBox').innerHTML = h;
}
function selApply() {
  const [t, id] = ED.sel, v = k => +$('f_' + k).value;
  if (t === 'marker') world({op: 'set_marker', id: +id, x: v('x'), y: v('y'), facing_deg: v('facing'), sigma_m: v('sigma'), center_z: v('z'), size_m: v('size')});
  else if (t === 'start') world({op: 'set_start', x: v('x'), y: v('y'), heading_deg: v('facing'), sigma_m: v('sigma'), sigma_deg: v('sigdeg')});
  else if (t === 'task') world({op: 'set_task', name: id, x: v('x'), y: v('y'), heading_deg: v('facing')});
  else if (t === 'obs') world({op: 'move_obstacle', uid: id, x: v('x'), y: v('y'), r: v('r')});
  else if (t === 'wp') { const nn = $('f_wname').value.trim(), hv = $('f_wh').value; world({op: 'set_waypoint', name: id, new_name: nn && nn !== id ? nn : undefined, x: v('x'), y: v('y'), heading_deg: hv === '' ? null : +hv, tol_m: v('tol'), pass_through: $('f_wpass').checked});
    if (nn && nn !== id) ED.sel = ['wp', nn]; }
}
// ---- excavation / dump points of the zone mission (autonomy/zone_points.py)
function setZonePoint(a) { world({op: 'set_zone_point', ...a}).then(r => { if (!r || !r.ok) alert('The ' + a.which + ' point was not saved. The reason is in the Log tab.'); }); }
function typeZonePoint(which) {
  const x = $('zp_' + which + '_x').value.trim(), y = $('zp_' + which + '_y').value.trim();
  if (x === '' || y === '') { alert('Type both x and y for the ' + which + ' point.'); return; }
  setZonePoint({which, from_x: +x, from_y: +y});
}
function zoneRender() {
  const z = (W && W.zone_points) || {};
  for (const [n, p] of Object.entries(z)) for (const k of ['x', 'y']) { const e = $('zp_' + n + '_' + k); if (e) e.placeholder = (+p['from_' + k]).toFixed(2); }   // the saved value, never over what is being typed
  $('zonePts').innerHTML = Object.keys(z).length ? Object.entries(z).map(([n, p]) => `<div>${n}: ${fmt(p.from_x)} m right, ${fmt(p.from_y)} m down from the start corner</div>`).join('') : 'no zone mission';
}
// ---- waypoints and routes (Setup tab; drawn on every map)
const RCOL = ['#ffca28', '#4dd0e1', '#ba68c8', '#aed581', '#ff8a65'];
function drawWaypoints(c, px, sc) {
  const names = Object.keys(W.waypoints), idx = {}; names.forEach((n, i) => idx[n] = i + 1);
  Object.entries(W.routes || {}).forEach(([rn, list], k) => { const pts = list.filter(n => W.waypoints[n]).map(n => px(W.waypoints[n].x, W.waypoints[n].y));
    if (pts.length < 2) return; c.strokeStyle = RCOL[k % RCOL.length]; c.setLineDash((W.route_active && W.route_active.name === rn) ? [] : [6, 4]); c.lineWidth = (W.route_active && W.route_active.name === rn) ? 3 : 1.5; c.beginPath();
    pts.forEach((q, i) => i ? c.lineTo(q[0], q[1]) : c.moveTo(q[0], q[1])); c.stroke(); c.setLineDash([]); c.lineWidth = 1;
    for (let i = 1; i < pts.length; i++) { const a = pts[i - 1], b = pts[i], ang = Math.atan2(b[1] - a[1], b[0] - a[0]), mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
      c.beginPath(); c.moveTo(mx + Math.cos(ang) * 6, my + Math.sin(ang) * 6); c.lineTo(mx - Math.cos(ang) * 5 - Math.sin(ang) * 4, my - Math.sin(ang) * 5 + Math.cos(ang) * 4); c.lineTo(mx - Math.cos(ang) * 5 + Math.sin(ang) * 4, my - Math.sin(ang) * 5 - Math.cos(ang) * 4); c.closePath(); c.fillStyle = RCOL[k % RCOL.length]; c.fill(); } });
  for (const [n, w] of Object.entries(W.waypoints)) { const [x, y] = px(w.x, w.y), sel = ED.sel && ED.sel[0] === 'wp' && ED.sel[1] === n;
    const act = W.route_active && W.route_active.wps[W.route_active.i] === n;
    c.beginPath(); c.arc(x, y, Math.max(3, w.tol_m * sc), 0, 7); c.strokeStyle = '#26c6da66'; c.stroke();
    c.beginPath(); if (w.pass_through) { c.moveTo(x, y - 7); c.lineTo(x + 7, y); c.lineTo(x, y + 7); c.lineTo(x - 7, y); c.closePath(); } else c.arc(x, y, 6, 0, 7);
    c.fillStyle = act ? '#ff7043' : '#26c6da'; c.fill(); c.strokeStyle = sel ? '#fff' : '#0b6'; c.lineWidth = sel ? 2.5 : 1; c.stroke(); c.lineWidth = 1;
    if (w.heading_deg != null) { const r = w.heading_deg * Math.PI / 180, [x1, y1] = px(w.x + Math.cos(r) * 0.35, w.y + Math.sin(r) * 0.35); c.strokeStyle = '#26c6da'; c.lineWidth = 2; c.beginPath(); c.moveTo(x, y); c.lineTo(x1, y1); c.stroke(); c.lineWidth = 1; }
    c.fillStyle = '#b2ebf2'; c.font = 'bold 11px system-ui'; c.fillText(idx[n] + ' ' + n, x + 8, y - 8); }
}
let ROUTE = '';
function routeRender() {
  if (!W || !W.routes) return; const names = Object.keys(W.routes), sel = $('routeSel');
  if (document.activeElement !== sel) { sel.innerHTML = names.map(n => `<option ${n === ROUTE ? 'selected' : ''}>${n}</option>`).join(''); if (!names.includes(ROUTE)) ROUTE = names[0] || ''; sel.value = ROUTE; }
  const list = W.routes[ROUTE] || [];
  $('routeList').innerHTML = list.length ? list.map((n, i) => `<div>${i + 1}. ${n} <button onclick="routeMove(${i},-1)">&uarr;</button><button onclick="routeMove(${i},1)">&darr;</button><button onclick="routeRemove(${i})">&times;</button></div>`).join('') : '<span class="small">empty route: select a waypoint and press "Add selected waypoint"</span>';
}
$('routeSel').onchange = e => { ROUTE = e.target.value; routeRender(); };
function routeSave(list) { if (ROUTE) world({op: 'set_route', name: ROUTE, wps: list}); }
function routeNew() { const n = $('newRoute').value.trim(); if (!n) return; ROUTE = n; $('newRoute').value = ''; world({op: 'set_route', name: n, wps: []}); }
function routeDel() { if (ROUTE && confirm('Delete route ' + ROUTE + '?')) world({op: 'del_route', name: ROUTE}); }
function routeAddSel() { if (!ROUTE) { alert('Create a route first'); return; } if (!ED.sel || ED.sel[0] !== 'wp') { alert('Select a waypoint on the map first'); return; } routeSave((W.routes[ROUTE] || []).concat([ED.sel[1]])); }
function routeMove(i, d) { const l = (W.routes[ROUTE] || []).slice(), j = i + d; if (j < 0 || j >= l.length) return; [l[i], l[j]] = [l[j], l[i]]; routeSave(l); }
function routeRemove(i) { const l = (W.routes[ROUTE] || []).slice(); l.splice(i, 1); routeSave(l); }
function routeDrive() { if (!ROUTE) return; if (confirm('Drive route ' + ROUTE + ' now? The rover will move (safety stays on; manual and E-STOP win). Needs stage 4+.')) cmd('drive_route', ROUTE); }
msc.addEventListener('contextmenu', e => { e.preventDefault(); if (!W) return; const [mx, my] = evPos(e), h = hit(mx, my); if (h && h[0] === 'wp') world({op: 'del_waypoint', name: h[1]}); });
$('arenaSel').onchange = e => { if (confirm('Switch the arena layout to ' + e.target.value + '? The core is rebuilt (stop the rover first).')) world({op: 'arena', file: e.target.value}); };
$('flipH').onclick = () => world({op: 'flip', h: !(S.flips && S.flips.h), v: !!(S.flips && S.flips.v)});
$('flipV').onclick = () => world({op: 'flip', h: !!(S.flips && S.flips.h), v: !(S.flips && S.flips.v)});
async function worldLoop() {
  if (TAB === 'setup' || TAB === 'dash' || TAB === 'vis') {
    if (!ED.drag) { try { W = await getj('/api/world'); } catch (e) {} }
    if (TAB === 'dash') drawMap($('mapDash'));
    else if (TAB === 'setup') { routeRender(); zoneRender(); drawMap($('mapSetup')); const a = document.activeElement; if (!ED.drag && !(a && (a.id || '').startsWith('f_'))) showSel(); }
  }
  setTimeout(worldLoop, TAB === 'setup' ? 300 : 600);
}
worldLoop();

// ================================================================ STATUS / DASHBOARD
function renderTagcal(t) {
  $('tagcalCard').style.display = t ? '' : 'none';
  if (!t) return;
  $('tagcalSave').disabled = !(t.active && t.ok);
  const at = p => `(${fmt(p.x)}, ${fmt(p.y)}) facing ${fmt(p.facing_deg, 0)}`;
  const seen = Object.entries(t.seen || {}).map(([k, n]) => `tag ${k}: ${n}`).join(', ');
  $('tagcalRes').innerHTML = (t.active ? `Measuring: ${t.frames || 0} frames with tag ${t.reference == null ? 0 : t.reference}. ${seen}<br>` : '') + (t.why || '') +
    (t.tags.length ? '<table class="tbl"><tr><th>tag</th><th>arena file</th><th>measured</th><th>moved m</th><th>spread m / deg</th><th>frames</th></tr>' +
      t.tags.map(r => `<tr><td>${r.id}</td><td>${at(r.old)}</td><td>${at(r.new)}</td><td>${fmt(r.moved_m)}</td><td>${r.spread_m.join(' / ')} / ${r.spread_deg}</td><td>${r.n}</td></tr>`).join('') + '</table>' +
      t.distances.map(d => `tags ${d.a}-${d.b}: measured ${fmt(d.measured_m)} m, file ${fmt(d.file_m)} m`).join('<br>') +
      `<br>Flip vertical after saving: ${t.flip_v ? 'on (dump on the left)' : 'off (dump on the right)'}. Check one distance by tape before you save.` : '');
}
function render(s) {
  renderTagcal(s.tagcal);
  buildOnce(s);
  const m = s.mission || '-';
  chip($('cMission'), 'Mission: ' + m + (s.target != null ? '  ' + (typeof s.target == 'string' ? s.target : 'tag ' + s.target) : ''), m === 'FAULT' ? 'bad' : m === 'GOTO' ? 'acc' : m === 'DONE' ? 'ok' : '');
  chip($('cNav'), 'Nav: ' + (s.nav || '-'));
  if (window.recChip) recChip(s);
  chip($('cLink'), s.waiting ? 'waiting for rover data' : s.link ? 'motor link ok' : 'motor link DOWN', s.waiting ? 'warn' : s.link ? 'ok' : 'bad');
  $('cMan').style.display = s.manual ? '' : 'none';
  if (document.activeElement !== $('stage')) $('stage').value = s.stage;
  const bn = $('banner');
  if (s.estop) { bn.style.display = 'block'; bn.style.background = '#47191b'; bn.textContent = 'EMERGENCY STOP active. Press Clear, then Start.'; }
  else if (m === 'FAULT') { bn.style.display = 'block'; bn.style.background = '#47191b'; bn.textContent = 'Mission stopped: ' + (s.reason || 'fault') + '.  Fix it, then press Retry (keeps the map and pose) or Start.'; }
  else if (s.health && s.health.problems && s.health.problems.length) { bn.style.display = 'block'; bn.style.background = '#3d3010'; bn.textContent = s.health.problems.join('  |  '); }
  else bn.style.display = 'none';
  const p = s.pose, c = s.cmd || {}, sf = s.safety || {}, l = s.lidar || {}, ni = s.nav_info || {}, im = s.imu || {};
  $('kv').innerHTML = kvRows([
    ['Stage', s.stage_names[s.stage]], ['Mode', `${s.mission_mode}  step ${s.step + 1}/${s.steps}`], ['Reason / limit', s.reason || '-'],
    ['Target dist / bearing', ni.d != null ? `${ni.d} m / ${ni.beta} deg (${ni.src || ''})` : '-'],
    ['Command', `v ${fmt(c.v)} m/s  w ${fmt(c.w)} rad/s` + (c.pwm ? `  pivot PWM ${c.pwm}` : '')],
    ['Pose estimate', p ? `${fmt(p.x)}, ${fmt(p.y)}  yaw ${fmt(p.yaw * 57.2958, 0)} deg  ±${fmt(p.std)} m ${p.trusted ? '(trusted)' : ''}` : 'not localised'],
    ['Tags in view', (s.tags || []).map(t => `ID${t.id} @ ${t.range} m`).join(', ') || 'none'],
    ['IMU', s.imu ? (im.ok ? `yaw ${fmt((im.world ?? im.raw) * 57.3, 0)}  roll ${im.roll}  pitch ${im.pitch}  speed scale ${im.scale}` + (im.slip ? '  SLIP' : '') + (im.stalled ? '  STALLED' : '') + (im.tilt ? '  TILT' : '') : `NO DATA: heading from ${im.heading_from === 'camera' ? 'the camera' : im.heading_from || 'the motor commands'} only, it drifts`) : 'off'],
    ['Odometry from', s.odo + (s.enc ? `  (encoders ${s.enc.state}${s.enc.reason ? ': ' + s.enc.reason : ''})` : '')],
    ['LiDAR', l.pts ? `${l.pts} pts, front clear ${fmt(l.front)} m, age ${fmt(l.age)} s` : '-'],
    ['Safety', (sf.limit || 'clear') + (sf.scale < 1 ? `  (slowed to ${Math.round(sf.scale * 100)}%)` : '')],
    ['SLAM', s.slam ? `score ${s.slam.score ?? '-'}  keyframes ${s.slam.nodes}  loops ${s.slam.loops}  matches ${s.slam.n_accepted}/${s.slam.matches}` : 'off'],
    ['Mechanism', s.mech ? `${s.mech.state} ${s.mech.action || ''} ${s.mech.result || ''}` : '-'],
    ['Loop', `${s.loop_hz || s.fps || '-'} Hz, camera ${s.cam_fps || '-'} fps`]]);
  $('camNote').textContent = (s.tags || []).length ? 'tag seen' : 'no tag'; $('camNote').className = 'chip ' + ((s.tags || []).length ? 'ok' : '');
  $('toggles').innerHTML = s.toggles.map(t => `<div class="tg"><span>${t.label}</span><div class="sw ${t.value ? 'on' : ''}" onclick="post('/api/param',{path:'${t.path}',value:${!t.value}})"></div></div>`).join('');
  $('features').innerHTML = s.feature_names.map(f => `<div class="tg"><span>${f}</span><div class="sw ${s.features[f] ? 'on' : ''}" onclick="cmd('feature',{name:'${f}',on:${!s.features[f]}})"></div></div>`).join('');
  if (document.activeElement !== $('tour')) $('tour').value = (s.tour || []).join(',');
  if (document.activeElement !== $('mode')) $('mode').value = s.mission_cfg_mode;
  const ra = document.activeElement && document.activeElement.dataset && document.activeElement.dataset.role;
  if (!ra) $('roles').innerHTML = '<span class="small">Roles (cycle mode):</span>' + Object.entries(s.roles || {}).map(([k, v]) =>
    `<label class="small">${k}</label><input data-role="${k}" type="text" size="8" value="${v}" onchange="cmd('set_role',{role:'${k}',value:this.value})">`).join('');
  s.params.forEach(q => { if (dragging !== q.path) { const r = $('r_' + q.path); if (r && document.activeElement !== r) { r.value = q.value; $('v_' + q.path).textContent = q.value; } } });
  if (s.arena && document.activeElement !== $('arenaSel')) {
    const as = $('arenaSel'), want = s.arena.files.join('|');
    if (as.dataset.k !== want) { as.innerHTML = s.arena.files.map(f => `<option>${f}</option>`).join(''); as.dataset.k = want; }
    as.value = s.arena.file; $('arenaInfo').textContent = 'saved layout, learned tags and map: ' + s.arena.data_dir;
  }
  $('flipH').classList.toggle('on', !!(s.flips && s.flips.h)); $('flipV').classList.toggle('on', !!(s.flips && s.flips.v));
  renderNarr(s); renderChain(s); renderRates(s); renderCamInfo(s);
  if (TAB === 'sens') { renderSens(s); renderTimingTbl(s); } if (TAB === 'vis') renderVis(s); if (TAB === 'tools') renderTools(s); if (TAB === 'conn') renderConn(s); if (TAB === 'dash') renderRearDash(s);
  renderST(s.selftest);
}

// ================================================================ SENSORS
function bars(el, items, max) {
  el.innerHTML = items.map(([n, v, txt]) => { const w = Math.min(Math.abs(v) / max, 1) * 50;
    return `<div class="row" style="margin:3px 0"><span style="width:70px" class="small">${n}</span><div class="bar" style="flex:1"><i class="${v < 0 ? 'neg' : ''}" style="${v < 0 ? `right:50%;width:${w}%` : `left:50%;width:${w}%`}"></i></div><span style="width:70px;text-align:right" class="small">${txt}</span></div>`; }).join('');
}
function renderSens(s) {
  const im = s.imu || {}; drawAtt(im);
  $('attKv').innerHTML = s.imu ? kvRows([['Roll / pitch', `${im.roll} / ${im.pitch} deg`], ['Yaw (world / raw)', `${fmt((im.world ?? 0) * 57.3, 1)} / ${fmt((im.raw ?? 0) * 57.3, 1)} deg`],
    ['Accel forward / left', `${im.a_f} / ${im.a_l} m/s²`], ['Yaw rate', `${fmt((im.wz || 0) * 57.3, 1)} deg/s`], ['Speed (IMU fused)', `${im.v} m/s`], ['Vibration (RMS)', im.vib],
    ['Slip ratio / turn ratio', `${im.slip_ratio} / ${im.turn_ratio}`], ['Speed scale', im.scale], ['Yaw uncertainty', `${fmt((im.drift_sigma || 0) * 57.3, 1)} deg`],
    ['Flags', [im.slip && 'SLIP', im.stalled && 'STALLED', im.tilt && 'TILT', im.bump && 'BUMP'].filter(Boolean).join(' ') || 'ok']]) : '<span class="small">IMU off (stage 2+)</span>';
  const cal = im.cal || [0, 0, 0, 0], nm = ['sys', 'gyro', 'accel', 'mag (off)'];
  $('calBars').innerHTML = cal.map((v, i) => `<div class="row" style="margin:2px 0"><span style="width:70px" class="small">${nm[i]}</span><div class="bar" style="flex:1"><i style="left:0;width:${v / 3 * 100}%;background:${v >= 3 ? 'var(--ok)' : v >= 2 ? 'var(--warn)' : 'var(--bad)'}"></i></div><span class="small">${v}</span></div>`).join('');
  const wh = s.wheels;
  if (wh) { bars($('wheelBars'), ['FL', 'FR', 'RL', 'RR'].map(n => [n, wh['slip_' + n] * 100, (wh['slip_' + n] * 100).toFixed(0) + '%']), 100);
    $('wheelKv').innerHTML = kvRows([['Rim speeds m/s (FL FR RL RR)', ['FL', 'FR', 'RL', 'RR'].map(n => wh['v_' + n]).join(' / ')], ['Front-rear skid L / R', `${(wh.skid_left * 100).toFixed(0)}% / ${(wh.skid_right * 100).toFixed(0)}%`],
      ['Yaw rate encoders vs gyro', `${fmt(wh.yaw_rate_enc)} rad/s (${wh.yaw_err_pct}% off)`], ['Worst wheel', wh.worst || 'none']]);
    $('wheelNote').textContent = 'slip = how much faster a wheel turns than the chassis moves at that corner (+ spinning, - dragged). Reference: IMU.'; }
  else { $('wheelBars').innerHTML = ''; $('wheelKv').innerHTML = ''; $('wheelNote').textContent = 'No 4-wheel encoder data (stage 3+ with encoders; the real motor firmware has USE_ENCODERS=false).'; }
  const op = s.odom_pct || {}; $('odoRef').textContent = op.ref ? '(reference: ' + op.ref + ', last 10 s)' : '';
  bars($('odoBars'), Object.entries(op).filter(([k]) => k !== 'ref').map(([k, v]) => [k, v, v.toFixed(1) + '%']), 50);
  $('odoKv').innerHTML = kvRows(Object.entries(s.odom_dist || {}).map(([k, v]) => [`distance (${k})`, v + ' m']));
  const co = s.collect;
  $('collKv').innerHTML = co ? kvRows([['Last pass index', co.index], ['Estimated mass', co.est_kg + ' kg'], ['Speed deficit under load', co.resistance], ['Pitch shift', co.pitch_shift_deg + ' deg'], ['Weighed', co.measured_kg ?? '-']]) : '<span class="small">no excavation pass yet</span>';
}
let attView = {yaw: 0.6, pitch: -1.15}, attDrag = null;
$('att').addEventListener('mousedown', e => { attDrag = [e.clientX, e.clientY, attView.yaw, attView.pitch]; });
window.addEventListener('mousemove', e => { if (attDrag) { attView.yaw = attDrag[2] + (e.clientX - attDrag[0]) * 0.01; attView.pitch = Math.max(-1.6, Math.min(0, attDrag[3] + (e.clientY - attDrag[1]) * 0.01)); } });
window.addEventListener('mouseup', () => { attDrag = null; });
function drawAtt(im) {
  const cv = $('att'); const w = cv.getBoundingClientRect().width | 0; if (w && cv.width !== w) cv.width = w;
  const c = cv.getContext('2d'), W_ = cv.width, H_ = cv.height; c.clearRect(0, 0, W_, H_); c.fillStyle = '#10151b'; c.fillRect(0, 0, W_, H_);
  const roll = (im.roll || 0) * Math.PI / 180, pitch = (im.pitch || 0) * Math.PI / 180, yaw = (im.world ?? im.raw ?? 0) || 0;
  const R = (rx, ry, rz) => { const cs = Math.cos, sn = Math.sin; return v => { let [x, y, z] = v; let y1 = y * cs(rx) - z * sn(rx), z1 = y * sn(rx) + z * cs(rx); y = y1; z = z1;
    let x1 = x * cs(ry) + z * sn(ry), z2 = -x * sn(ry) + z * cs(ry); x = x1; z = z2; let x2 = x * cs(rz) - y * sn(rz), y2 = x * sn(rz) + y * cs(rz); return [x2, y2, z]; }; };
  const body = R(roll, -pitch, 0), view = v => R(attView.pitch, 0, 0)(R(0, 0, attView.yaw)(v));
  const L = 1.0, Wd = 0.6, Hh = 0.25;
  const vs = [[-L/2,-Wd/2,-Hh/2],[L/2,-Wd/2,-Hh/2],[L/2,Wd/2,-Hh/2],[-L/2,Wd/2,-Hh/2],[-L/2,-Wd/2,Hh/2],[L/2,-Wd/2,Hh/2],[L/2,Wd/2,Hh/2],[-L/2,Wd/2,Hh/2]].map(v => view(body(v)));
  const faces = [[0,1,2,3,'#22303f'],[4,5,6,7,'#2f5f8a'],[0,1,5,4,'#27455f'],[2,3,7,6,'#27455f'],[1,2,6,5,'#c0392b'],[0,3,7,4,'#27455f']];
  const sc = Math.min(W_, H_) * 0.32, cx = W_ / 2, cy = H_ / 2 + 10;
  c.strokeStyle = '#33404f'; c.beginPath(); for (let a = 0; a <= 64; a++) { const t = a / 64 * 2 * Math.PI, q = view([Math.cos(t) * 1.1, Math.sin(t) * 1.1, 0]); const X = cx + q[0] * sc, Y = cy - q[2] * sc; a ? c.lineTo(X, Y) : c.moveTo(X, Y); } c.stroke();
  faces.map(f => ({f, d: f.slice(0, 4).reduce((a, i) => a + vs[i][1], 0)})).sort((a, b) => b.d - a.d).forEach(({f}) => { c.beginPath();
    f.slice(0, 4).forEach((i, k) => { const X = cx + vs[i][0] * sc, Y = cy - vs[i][2] * sc; k ? c.lineTo(X, Y) : c.moveTo(X, Y); }); c.closePath(); c.fillStyle = f[4]; c.fill(); c.strokeStyle = '#8fa6bd'; c.stroke(); });
  c.fillStyle = '#8c99a8'; c.font = '12px system-ui'; c.fillText(`roll ${im.roll ?? 0}°  pitch ${im.pitch ?? 0}°  yaw ${(yaw * 57.3).toFixed(0)}°   (red face = front)`, 8, 16);
  const hx = W_ - 38, hy = 38; c.strokeStyle = '#44566a'; c.beginPath(); c.arc(hx, hy, 28, 0, 7); c.stroke(); c.strokeStyle = '#4dd0e1'; c.lineWidth = 3; c.beginPath(); c.moveTo(hx, hy); c.lineTo(hx + Math.cos(yaw) * 26, hy - Math.sin(yaw) * 26); c.stroke(); c.lineWidth = 1;
}
// ---- graphs
let sigNames = [], sigSel = new Set(['cmd.v', 'imu.v', 'imu.wz_deg']), paused = false, chartData = null;
const PRESETS = {Motion: ['cmd.v', 'cmd.w', 'imu.v', 'imu.wz_deg'], IMU: ['imu.roll', 'imu.pitch', 'imu.a_f', 'imu.a_l', 'imu.vib', 'imu.slip_ratio', 'imu.scale'],
  Wheels: ['wheel.slip_FL', 'wheel.slip_FR', 'wheel.slip_RL', 'wheel.slip_RR', 'wheel.skid_left', 'wheel.skid_right', 'wheel.yaw_err_pct'],
  'Odometry %': ['odom_err_pct.cmd', 'odom_err_pct.enc', 'odom_err_pct.imu', 'odom_err_pct.vo', 'odom_err_pct.ekf'], Pose: ['pose.x', 'pose.y', 'pose.yaw_deg', 'pose.std', 'truth.pos_err', 'truth.yaw_err_deg'],
  SLAM: ['slam.score', 'slam.nodes', 'slam.loops', 'slam.landmarks', 'pose.std'], Perception: ['lidar.front', 'depth.min_range', 'depth.craters', 'yolo.n', 'yolo.fps', 'vo.speed', 'tag.range'],
  Hardware: ['hw.pwm_left', 'hw.pwm_right', 'hw.link_load', 'hw.scan_hz', 'hw.imu_hz', 'loop.hz', 'camera.fps']};
$('presets').innerHTML = Object.keys(PRESETS).map(k => `<button data-p="${k}">${k}</button>`).join('');
$('presets').onclick = e => { const p = e.target.dataset.p; if (!p) return; sigSel = new Set(PRESETS[p]); renderSigList(); };
$('gPause').onclick = () => { paused = !paused; $('gPause').textContent = paused ? 'Resume' : 'Pause'; };
$('sigFilter').oninput = renderSigList;
async function loadSigNames() { try { sigNames = await getj('/api/series/names'); renderSigList(); } catch (e) {} }
function renderSigList() { const f = $('sigFilter').value.toLowerCase(); $('sigList').innerHTML = sigNames.filter(n => n.includes(f)).map(n => `<label><input type="checkbox" data-s="${n}" ${sigSel.has(n) ? 'checked' : ''}> ${n}</label>`).join(''); }
$('sigList').onchange = e => { const n = e.target.dataset.s; if (!n) return; e.target.checked ? sigSel.add(n) : sigSel.delete(n); };
const COL = ['#4da3ff', '#3ecf8e', '#ffb300', '#ff6b6b', '#ba68c8', '#4dd0e1', '#f06292', '#aed581', '#ffd54f', '#90a4ae', '#ff8a65', '#7986cb'];
async function chartLoop() {
  if (TAB === 'sens' && !paused && sigSel.size) { try { chartData = await getj('/api/series?names=' + [...sigSel].join(',') + '&max=700'); drawChart(+$('win').value); } catch (e) {} }
  if (TAB === 'sens' && !sigNames.length) loadSigNames();
  setTimeout(chartLoop, 500);
}
chartLoop();
function drawChart(win) {
  const cv = $('chart'), w = cv.getBoundingClientRect().width | 0; if (w && cv.width !== w) cv.width = w;
  const c = cv.getContext('2d'), W_ = cv.width, H_ = cv.height; c.clearRect(0, 0, W_, H_); c.fillStyle = '#10151b'; c.fillRect(0, 0, W_, H_);
  const d = chartData; if (!d || !d.t.length) return; const tmax = d.t[d.t.length - 1], tmin = tmax - win, sep = $('sep').checked;
  c.strokeStyle = '#26303c'; c.fillStyle = '#667'; c.font = '11px system-ui';
  for (let i = 0; i <= 6; i++) { const x = 40 + (W_ - 50) * i / 6; c.beginPath(); c.moveTo(x, 6); c.lineTo(x, H_ - 18); c.stroke(); c.fillText((tmin + (tmax - tmin) * i / 6).toFixed(0) + 's', x - 10, H_ - 4); }
  let k = 0, leg = ''; const gmin = {}, gmax = {};
  if (!sep) { let lo = 1e18, hi = -1e18; for (const n of sigSel) (d[n] || []).forEach((v, i) => { if (v != null && d.t[i] >= tmin) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }); for (const n of sigSel) { gmin[n] = lo; gmax[n] = hi; }
    c.fillStyle = '#8c99a8'; c.fillText(isFinite(hi) ? hi.toFixed(2) : '', 2, 14); c.fillText(isFinite(lo) ? lo.toFixed(2) : '', 2, H_ - 22); }
  for (const n of sigSel) {
    const ys = d[n] || []; let lo = 1e18, hi = -1e18; ys.forEach((v, i) => { if (v != null && d.t[i] >= tmin) { lo = Math.min(lo, v); hi = Math.max(hi, v); } });
    if (sep) { gmin[n] = lo; gmax[n] = hi; }
    let a = gmin[n], b = gmax[n]; if (!(b > a)) { a = (isFinite(a) ? a : 0) - 1; b = (isFinite(b) ? b : 0) + 1; }
    const col = COL[k % COL.length]; k++; c.strokeStyle = col; c.beginPath(); let st = false, last = null;
    ys.forEach((v, i) => { if (v == null || d.t[i] < tmin) { st = false; return; } const x = 40 + (W_ - 50) * (d.t[i] - tmin) / win, y = H_ - 18 - (H_ - 30) * (v - a) / (b - a); st ? c.lineTo(x, y) : c.moveTo(x, y); st = true; last = v; });
    c.stroke();
    leg += `<span><i style="background:${col}"></i>${n} <b>${last == null ? '-' : (+last).toFixed(3)}</b> <small>[${isFinite(lo) ? lo.toFixed(2) : '-'} .. ${isFinite(hi) ? hi.toFixed(2) : '-'}]</small></span>`;
  }
  $('chartLegend').innerHTML = leg;
}

// ================================================================ VISION / SLAM
let depthT = 0, rearT = 0;
function renderVis(s) {
  if (s.depth && Date.now() - depthT > 400) { depthT = Date.now(); $('depthImg').src = '/depth.jpg?' + depthT; }
  $('rearCard').style.display = s.rear ? '' : 'none';
  if (s.rear && Date.now() - rearT > 500) { rearT = Date.now(); $('rearImg').src = '/rear.jpg?' + rearT; }
  const of = s.odom_fuse, src = of && of.sources || {}, one = n => src[n] ? `${src[n].speed === null ? '-' : fmt(src[n].speed) + ' m/s'}, ${esc(src[n].state)}${src[n].ratio === null ? '' : ' (x' + src[n].ratio + ' of the base)'}` : 'nothing yet';
  $('rearKv').innerHTML = s.rear ? kvRows([['Tags in view', s.rear.tags.length ? s.rear.tags.join(', ') : 'none'], ['Floor motion', one('rear')], ['Tags used', s.rear.trust ? 'yes' : 'not yet: ' + esc(s.rear.text || 'being checked')]]) : '';
  $('fuseKv').innerHTML = !of ? '<span class="small">off (odometry.fuse.enabled)</span>' : of.error ? esc(of.error) : kvRows([['Position moves with', esc(s.odo)], ['Fusion', of.steers ? 'moves the position' : 'measures only'],
    ['Base', esc(of.base)], ['Front camera', one('front')], ['Rear camera', one('rear')], ['LiDAR', one('lidar')], ['True / base distance', 'x' + of.slip], ['Sideways', fmt(of.side_mps) + ' m/s, ' + fmt(of.side_total_m) + ' m so far']]);
  const d = s.depth; $('depthKv').innerHTML = d ? kvRows([['Nearest', fmt(d.min_range) + ' m'], ['Valid pixels', Math.round(d.valid * 100) + '%'], ['Obstacle bins', d.obstacles], ['Crater cells', d.craters], ['Floor residual', fmt(d.floor, 3) + ' m (0 = calibrated)']]) : '<span class="small">depth camera off (Sensors on / off)</span>';
  const ai = s.ai, mdp = s.monodepth, la = ai && ai.last && ai.last.marker;
  $('aiKv').innerHTML = (ai || mdp) ? kvRows([
    ['VLM', ai ? esc(ai.backend) + (ai.error ? ' (' + esc(ai.error) + ')' : '') : 'off'],
    ['VLM calls / fails', ai ? `${ai.calls} / ${ai.fails} (parse ${ai.parse_fail})` : '-'],
    ['VLM latency p50 / p90', ai && ai.ms_p50 != null ? `${ai.ms_p50} / ${ai.ms_p90} ms` : '-'],
    ['Last marker answer', la ? (la.seen ? `seen, bearing ${la.bearing_deg} deg, conf ${la.conf}` : 'none') + (la.error ? ' ' + esc(la.error) : '') : '-'],
    ['Mono depth', mdp ? (mdp.error ? esc(mdp.error) : (mdp.loaded ? `${mdp.runs} images, ${mdp.ms_p50} ms` : 'loading model ...')) : 'off'],
    ['Nearest (mono depth)', mdp && mdp.last && mdp.last.near != null ? mdp.last.near + ' m' : '-']]) : '<span class="small">AI off</span>';
  const y = s.yolo; $('yoloKv').innerHTML = y ? kvRows([['Backend', y.backend], ['Rate', `${y.fps} /s (${y.ms} ms)`], ['Detections now', y.n], ['Learned landmarks', y.landmarks], ['Error', y.error || '-']]) : '<span class="small">YOLO off (Sensors on / off)</span>';
  $('yoloModels').innerHTML = y && y.models ? '<table class="tbl"><tr><th>model</th><th>state</th><th>device</th><th>size</th><th>ms</th><th>/s</th><th>now</th></tr>' + y.models.map(m =>
    `<tr title="${esc(m.model || '')}"><td>${esc(m.name)} <span class="small">(${m.role})</span></td><td class="${m.state === 'ok' ? 'ok' : m.problem ? 'bad' : ''}">${esc(m.state)}${m.error ? ': ' + esc(m.error) : ''}</td><td>${esc(m.device || '-')}</td><td>${m.imgsz || '-'}</td><td>${m.ms}</td><td>${m.hz}</td><td>${m.n}</td></tr>`).join('') + '</table>'
    + (y.seen && y.seen.length ? '<div>Sees: ' + y.seen.map(o => `${esc(o.label)} (${o.x}, ${o.y}) ${Math.round(o.conf * 100)}%`).join(', ') + '</div>' : '') : '';
  const z = s.zone, pc = s.plausibility;
  $('zoneKv').innerHTML = z ? kvRows([['Zone', `${esc(z.label)} (${Math.round(z.conf * 100)} % sure)`], ['Pose', `(${z.x}, ${z.y}) +- ${z.std} m`], ['Other candidates', Object.entries(z.probs || {}).map(([k, v]) => `${k} ${Math.round(v * 100)}%`).join(', ')],
    ['Pose check', pc ? (pc.doubtful ? '<b style="color:#e07070">DOUBTFUL</b>: ' + esc(pc.reasons.join('; ')) : 'ok') : '-'], ['Tags in view / expected', pc ? `${(pc.seen || []).join(',') || '-'} / ${(pc.expected || []).join(',') || '-'}` : '-'],
    ['LiDAR vs walls', pc && pc.lidar != null ? Math.round(pc.lidar * 100) + ' % match' : '-']]) : '<span class="small">no pose yet</span>';
  renderFilters(s);
  const tp = s.tag_passes; $('passKv').innerHTML = tp ? kvRows([['Mode', tp.mode === 'all' ? 'ALL passes, in parallel' : 'one pass, extra passes only after a miss'],
    ...(tp.passes || []).map(p => [p.name, `hits ${p.hits || 0} / ${p.frames || 0} searches, best ${p.wins || 0}, ${p.ms ?? '-'} ms`]), ['Passes agreeing (last)', Object.entries(tp.agree || {}).map(([k, v]) => 'tag ' + k + ': ' + v).join(', ') || '-']]) : '<span class="small">no camera</span>';
  const sl = s.slam; $('slamKv').innerHTML = sl ? kvRows([['Last match score', sl.score ?? '-'], ['Accepted / tried', `${sl.n_accepted} / ${sl.matches}`], ['Search window / jump', `${sl.window ?? '-'} / ${sl.jump ?? '-'} m`], ['Keyframes', sl.nodes], ['Loop closures', sl.loops], ['Optimisations', sl.optimisations], ['Landmarks used', sl.landmarks ?? 0]]) : '<span class="small">SLAM off (needs stage 5)</span>';
  const v = s.vo; $('voKv').innerHTML = v ? kvRows([['Working', v.ok], ['Inliers', v.inl], ['Speed', v.speed + ' m/s'], ['Distance', v.total + ' m'], ['Status', v.reason]]) : '<span class="small">visual odometry off</span>';
  if ($('tagsLearned')) $('tagsLearned').innerHTML = W && W.markers_learned && W.markers_learned.length ? W.markers_learned.map(m =>
    `tag ${m.id} at (${m.x.toFixed(2)}, ${m.y.toFixed(2)}) facing ${m.facing_deg.toFixed(0)} deg, +-${m.sigma_m.toFixed(2)} m, ${m.n} sightings${m.confirmed ? ' (confirmed)' : ''}`).join('<br>') : 'none yet';
  $('learned').innerHTML = W && W.learned && W.learned.length ? W.learned.map(o => `${o.kind} at (${o.x.toFixed(2)}, ${o.y.toFixed(2)}) r ${o.r.toFixed(2)} - ${o.hits} sightings (${o.src})`).join('<br>') : 'none yet';
}

// ================================================================ TOOLS
const SRC_COL = {cmd: '#9e9e9e', enc: '#ff9800', imu: '#66bb6a', vo: '#ba68c8', ekf: '#4dd0e1', slam: '#ffee58', truth: '#ffffff'};
function patStart() { post('/api/pattern', {action: 'start', name: $('patName').value, size: +$('patSize').value, speed: +$('patSpeed').value, turn: +$('patTurn').value}); }
function patMeasured() { post('/api/pattern', {action: 'measured', dx: +$('mx').value, dy: +$('my').value, dyaw: +$('mt').value}); }
let lastPat = null;
function renderTools(s) {
  const p = s.pattern; chip($('patState'), p.running ? 'running ' + p.name : (p.msg || 'idle'), p.running ? 'acc' : ''); $('patBar').style.width = (p.progress * 100) + '%';
  const r = p.result;
  if (!r && !lastPat) { const cv = $('patCv'), c = cv.getContext('2d'); c.fillStyle = '#10151b'; c.fillRect(0, 0, cv.width, cv.height);
    c.fillStyle = '#8c99a8'; c.font = '13px system-ui'; c.fillText('Paths appear here after a run.', 16, 28); }
  if (r && JSON.stringify(r) !== lastPat) { lastPat = JSON.stringify(r); const src = r.sources;
    const h = ['source', 'closure m', 'end fwd', 'end left', 'yaw°', 'path m'].concat(r.has_truth ? ['err vs truth m', 'rms m', 'path err %'] : []).concat(r.measured_end ? ['err vs tape m'] : []);
    $('patTable').innerHTML = '<table class="t"><tr>' + h.map(x => `<th>${x}</th>`).join('') + '</tr>' + Object.entries(src).map(([k, v]) => `<tr><td style="color:${SRC_COL[k]}">${k}</td><td>${v.closure_m}</td><td>${v.end[0].toFixed(3)}</td><td>${v.end[1].toFixed(3)}</td><td>${v.yaw_end_deg}</td><td>${v.path_m}</td>${r.has_truth ? `<td>${v.err_vs_truth_m ?? '-'}</td><td>${v.rms_vs_truth_m ?? '-'}</td><td>${v.path_err_pct ?? '-'}</td>` : ''}${r.measured_end ? `<td>${v.err_vs_measured_m ?? '-'}</td>` : ''}</tr>`).join('') + '</table>';
    const sg = r.segments || [];
    $('patTable').innerHTML += sg.length ? '<div class="small" style="margin-top:6px">Segments (requested vs measured by ' + (sg[0].source || '?') + '; held ' + (r.held_s || 0) + ' s)' + (r.failures && r.failures.length ? ' <b style="color:#ef5350">FAILED: ' + r.failures.map(f => 'segment ' + (f.index + 1) + ': ' + f.reason).join('; ') + '</b>' : '') + '</div><table class="t"><tr><th>#</th><th>kind</th><th>requested</th><th>measured</th><th>held s</th><th>result</th></tr>' + sg.map(x => `<tr><td>${x.index + 1}</td><td>${x.kind}</td><td>${x.requested} ${x.unit}</td><td>${x.measured} ${x.unit}</td><td>${x.held_s}</td><td>${x.ok ? 'ok' : x.reason}</td></tr>`).join('') + '</table>' : '';
    drawPat(r); $('patLegend').innerHTML = Object.keys(src).map(k => `<span><i style="background:${SRC_COL[k]}"></i>${k}</span>`).join(''); }
  const t = s.tuner;
  $('tunePrompt').innerHTML = t.prompt ? `<div class="prompt"><div style="margin-bottom:8px">${t.prompt.text}</div>${t.prompt.options.map(o => `<button class="acc" onclick="post('/api/tune',{action:'answer',value:'${o}'})">${o}</button>`).join(' ')}</div>`
    : (t.busy && t.announce ? `<div class="prompt"><div class="small">Now: ${esc(t.announce)}</div></div>` : '');
  const a = document.activeElement;
  if (!(a && a.dataset && a.dataset.exp))
    $('tuneList').innerHTML = t.experiments.map(e => { const st = t.settings[e.id] || {};
      return `<div class="step"><span class="badge ${e.status}">${e.status}</span><div><div class="t">${e.title}</div><div class="d">${e.desc}</div>
      <div class="row">${Object.entries(st).map(([k, v]) => `<span class="fld"><label class="small">${k}</label><input data-exp="${e.id}" data-key="${k}" type="text" size="${Array.isArray(v) ? 22 : 5}" value="${v}" onchange="tuneSet(this)"></span>`).join('')}</div>
      <div class="m">${e.msg || ''}</div>${e.table.length ? '<table class="t"><tr>' + Object.keys(e.table[0]).map(k => `<th>${k}</th>`).join('') + '</tr>' + e.table.map(r => '<tr>' + Object.values(r).map(v => `<td>${Array.isArray(v) ? v.join('/') : v}</td>`).join('') + '</tr>').join('') + '</table>' : ''}</div>
      <div><button onclick="post('/api/tune',{action:'run',ids:['${e.id}']})" ${t.busy ? 'disabled' : ''}>Run</button></div></div>`; }).join('') +
      `<div class="row"><button class="go" onclick="post('/api/tune',{action:'run',ids:['turn_sweep','heading_pid','ramps']})" ${t.busy ? 'disabled' : ''}>Run sweep + PID + ramps</button></div>`;
  $('tunePending').textContent = Object.keys(t.pending).length ? 'Pending (Apply / Save): ' + Object.entries(t.pending).map(([k, v]) => k + ' = ' + v).join(',  ') : '';
  const mi = s.memory || {}; $('memTable').innerHTML = '<table class="t"><tr><th>file</th><th>kB</th><th>age</th></tr>' + Object.entries(mi).map(([k, v]) => `<tr><td>${k}</td><td>${v.exists ? v.kb : '-'}</td><td>${v.age_s != null ? v.age_s + ' s' : '-'}</td></tr>`).join('') + '</table>';
}
function tuneSet(el) { const cur = S.tuner.settings[el.dataset.exp][el.dataset.key];
  const v = Array.isArray(cur) ? el.value.replace(/[\[\]]/g, '').split(',').map(Number) : +el.value; post('/api/tune', {action: 'setting', exp: el.dataset.exp, key: el.dataset.key, value: v}); }
function drawPat(r) {
  const cv = $('patCv'), w = cv.getBoundingClientRect().width | 0; if (w && cv.width !== w) cv.width = w;
  const c = cv.getContext('2d'); c.clearRect(0, 0, cv.width, cv.height); c.fillStyle = '#10151b'; c.fillRect(0, 0, cv.width, cv.height);
  let lo = [1e9, 1e9], hi = [-1e9, -1e9]; Object.values(r.paths).forEach(p => p.forEach(q => { lo = [Math.min(lo[0], q[0]), Math.min(lo[1], q[1])]; hi = [Math.max(hi[0], q[0]), Math.max(hi[1], q[1])]; }));
  const sp = Math.max(hi[0] - lo[0], hi[1] - lo[1], 0.5), sc = (Math.min(cv.width, cv.height) - 40) / sp, ox = 20 - lo[1] * -sc, oy = cv.height - 20 + lo[0] * sc;
  // forward = up, left = left
  for (const [k, p] of Object.entries(r.paths)) { c.strokeStyle = SRC_COL[k] || '#aaa'; c.lineWidth = k === 'truth' ? 3 : 1.5; c.beginPath();
    p.forEach((q, i) => { const x = cv.width / 2 - (q[1] - (lo[1] + hi[1]) / 2) * sc, y = oy - q[0] * sc; i ? c.lineTo(x, y) : c.moveTo(x, y); }); c.stroke(); }
  c.lineWidth = 1; c.fillStyle = '#8c99a8'; c.fillText('start: forward = up', 8, 14);
}

// ================================================================ CONNECTIONS
const rearShown = {};
function rearShow(id, rr) {                       // at most twice a second, only when the camera is on
  $(id).style.display = rr.connected ? '' : 'none';
  if (rr.connected && Date.now() - (rearShown[id] || 0) > 500) { rearShown[id] = Date.now(); $(id).src = '/rear.jpg?' + rearShown[id]; }
}
function renderRearDash(s) {
  const rr = (s.health || {}).rear || {};
  $('rearDashCard').style.display = rr.enabled ? '' : 'none';
  if (!rr.enabled) return;
  chip($('rearDashNote'), rr.ok ? 'live' : rr.problem || 'no picture', rr.ok ? 'ok' : 'bad');
  rearShow('rearDash', rr);
}
async function loadPorts() {
  try { const r = await getj('/api/ports'); $('connNote').style.display = r.hardware ? 'none' : ''; $('connNote').textContent = r.hardware ? '' : r.note || 'This is the simulator / Webots: there are no serial devices to connect. These controls work when you run main_real.py.';
    const opts = '<option value="auto">auto</option>' + r.serial.map(p => `<option>${p}</option>`).join('');
    ['motorPort', 'sensorPort', 'mechPort'].forEach(id => { $(id).innerHTML = opts; });
    $('portList').textContent = 'serial ports: ' + (r.serial.join(', ') || 'none found (is pyserial installed? is the board plugged in?)');
    const hc = S.hw_cfg || {};
    const pick = (id, v) => { if (v && [...$(id).options].some(o => o.value == v)) $(id).value = v; };
    pick('motorPort', hc.motor_port); pick('mechPort', hc.mechanism_port);
    if (hc.lidar_port && String(hc.lidar_port).startsWith('tcp')) $('sensorTcp').value = hc.lidar_port; else pick('sensorPort', hc.lidar_port);
    $('camIndex').innerHTML = [0, 1, 2, 3, 4, 5].map(i => `<option>${i}</option>`).join(''); if (hc.camera_index != null) $('camIndex').value = hc.camera_index;
    const dev = (S.health || {}).rear || {};
    $('rearDev').innerHTML = '<option value="auto">auto</option>' + (r.video || []).map(p => `<option value="${esc(p)}">${esc(p.split('/').pop())}</option>`).join('');
    pick('rearDev', dev.device);
    if (S.camera_source) $('camSource').value = S.camera_source; if (hc.lidar_baud) $('sensorBaud').value = hc.lidar_baud;
  } catch (e) {}
}
async function probeCams() { $('camProbe').textContent = 'probing cameras 0-5 ...'; const r = await getj('/api/ports?cams=1');
  $('camProbe').textContent = (r.cameras || []).map(c => `index ${c.index}: ${c.ok ? (c.size ? c.size.join('x') : c.note) : 'no frame'}`).join('  |  ') || 'none found'; }
function renderConn(s) {
  const h = s.health || {}, m = h.motor || {}, l = h.lidar || {}, c = h.camera || {}, me = h.mechanism || {};
  chip($('cMotor'), m.connected ? (m.link_ok ? 'connected ' + (m.port || '') : 'connected, silent') : 'not connected', m.connected && m.link_ok ? 'ok' : 'bad');
  chip($('cSensor'), l.connected ? 'connected ' + (l.port || '') : 'not connected', l.connected ? 'ok' : 'bad');
  chip($('cCam'), c.connected ? (c.ok ? (c.kind || 'ok') : 'no frames') : 'off', c.ok ? 'ok' : 'bad');
  const rr = h.rear || {};
  chip($('cRear'), rr.connected ? (rr.ok ? 'connected' : 'no picture') : rr.enabled ? 'not connected' : 'off', rr.ok ? 'ok' : rr.enabled ? 'bad' : '');
  $('rearNote').textContent = rr.problem || (rr.enabled ? '' : 'switched off (camera_rear.enabled in the settings)');
  rearShow('rearConn', rr);
  chip($('cMech'), me.connected ? 'connected ' + (me.port || '') : 'not connected', me.connected ? 'ok' : '');
  $('motorKv').innerHTML = m.connected ? kvRows([['CH5', m.ch5 ?? '-'], ['RC valid', m.rc_valid], ['Manual', m.manual], ['Sent PWM L / R', (m.sent_pwm || []).join(' / ')], ['ACKs / errors', `${m.acks} / ${m.errs}`]]) : '';
  const is = l.imustat || {};
  const rows = [['Scans', `${fmt(l.scan_hz, 1)} /s, ${l.pts_last || 0} points`], ['Link load', l.link_load != null ? Math.round(l.link_load * 100) + '% of ' + l.link_capacity_bps + ' B/s' : (l.bytes_per_s ? l.bytes_per_s + ' B/s' : '-')]];
  if (!l.rplidar) rows.push(['Handshake', l.hello ? 'HELLO_ACK ESP32_SENSOR' : 'none (original LiDAR-only sketch?)'], ['IMU', l.imu_present ? `present, ${fmt(l.imu_hz, 0)} Hz` : 'absent: LiDAR-only fallback'],
    ['BNO055', is.mode ? `${is.mode} cal ${is.sys}/${is.gyro}/${is.accel}/${is.mag}, offsets saved: ${is.saved ? 'yes' : 'no'}, ${is.temp} °C` : '-'], ['Replies', (l.replies || []).join(' ') || '-']);    // BNO055 board rows: not for an RPLIDAR
  $('sensorKv').innerHTML = kvRows(rows);
  $('connMsg').textContent = (s.connect && s.connect.msg) || ''; $('hwProblems').textContent = (h.problems || []).join('  |  ');
}

// ================================================================ LOG
let logEvents = [], logLast = 0; const LV = {DEBUG: 10, INFO: 20, WARN: 30, ERROR: 40}; let catSet = new Set(); const catOff = new Set();
async function logLoop() {
  try { const r = await getj('/api/log?level=DEBUG&since=' + logLast + '&limit=3000');
    if (r.last < logLast) { logEvents = []; logLast = 0; }
    if (r.events.length) { logEvents = logEvents.concat(r.events).slice(-6000); logLast = r.last; r.cats.forEach(c => catSet.add(c)); if (TAB === 'log' || TAB === 'dash') renderLog(); }
    $('logCount').textContent = `${logEvents.length} events (warnings ${r.counts.WARN || 0}, errors ${r.counts.ERROR || 0})`; } catch (e) {}
  setTimeout(logLoop, 1000);
}
logLoop();
function renderCats() { $('catBox').innerHTML = [...catSet].sort().map(c => `<label class="small"><input type="checkbox" data-c="${c}" ${catOff.has(c) ? '' : 'checked'}> ${c}</label> `).join(''); }
$('catBox').onchange = e => { const c = e.target.dataset.c; if (!c) return; e.target.checked ? catOff.delete(c) : catOff.add(c); renderLog(); };
$('lvl').onchange = renderLog; $('logQ').oninput = renderLog;
function evLine(e) { return `${e.wall} ${e.t.toFixed(1).padStart(7)}s [${e.level}] ${e.cat}: ${e.msg}` + (e.data ? '  ' + JSON.stringify(e.data) : ''); }
function renderLog() {
  if (TAB === 'dash') { $('logTail').innerHTML = logEvents.filter(e => e.level !== 'DEBUG').slice(-16).reverse().map(e => `<div class="lv-${e.level}">${e.wall} ${e.cat}: ${e.msg.replace(/</g, '&lt;')}</div>`).join(''); return; }
  renderCats(); const lv = LV[$('lvl').value], q = $('logQ').value.toLowerCase();
  const rows = logEvents.filter(e => LV[e.level] >= lv && !catOff.has(e.cat) && (!q || evLine(e).toLowerCase().includes(q)));
  const el = $('log'); el.innerHTML = rows.slice(-2000).map(e => `<div class="lv-${e.level}">${evLine(e).replace(/</g, '&lt;')}</div>`).join(''); if ($('logScroll').checked) el.scrollTop = el.scrollHeight;
}

// ================================================================ ARENA CARD (home page)
// The server decides and does the clearing (app.arena_reset); it refuses, and changes nothing, while the mission runs. This only asks and shows
// what was cleared (counts from the result).
async function arenaReset(level) {
  const ask = level === 'all'
    ? 'Reset everything: forget the map, the learned obstacles, the remembered tags and the saved pose (the pose goes back to the start pose). The layout (setup edits) stays.'
    : 'Clear the map and the learned obstacles. The layout stays.';
  if (!confirm(ask + '\n\nThe rover does not move. Continue?')) return;
  const r = await post('/api/cmd', {name: 'arena_reset', arg: {level}});
  const res = r.result || {};
  const cl = res.cleared || {};
  const counts = Object.entries(cl).filter(([, v]) => v && v !== true).map(([k, v]) => `${v} ${k.replace(/_/g, ' ')}`);
  const flags = Object.entries(cl).filter(([, v]) => v === true).map(([k]) => k);
  $('arenaRes').innerHTML = r.ok
    ? `<span class="ok2">Done (${esc(res.level)}).</span> Cleared: ${esc([...counts, ...flags].join(', ') || 'nothing learned yet')}. Files removed: ${esc((res.files || []).join(', ') || 'none')}.`
    : `<span class="todo">${esc(res.msg || 'not done (the server did not answer)')}</span>`;
}

// ================================================================ FULL SELF-TEST (no hands)
// The server decides which steps run and what they propose (selftest.run_full / full_report); this asks, shows the results page and
// applies the proposals with one confirmed button (selftest.apply_proposals, the same path as Save fixes).
function stFullRun(boxId) {
  const small = !!($(boxId) && $(boxId).checked);
  if (small && !confirm('Small motions are ALLOWED: the rover may pivot about 20-35 degrees by itself (depth-tag check).\n\nWheels on the floor, nothing within 1.5 m, power cut-off in reach. Start?')) return;
  post('/api/selftest', {action: 'full', allow_small: small}).then(r => stShowRefusal(r, 'full'));
  openST();
}
async function stFullApply() {
  const f = S.selftest && S.selftest.full;
  if (!f || !f.proposals || !f.proposals.length) return;
  const list = f.proposals.map(p => `${p.path}: ${fmtv(p.before)} -> ${fmtv(p.after)}`).join('\n');
  if (!confirm(`Apply all ${f.proposals.length} proposed setting(s)? They are written to the config (as Save fixes does):

${list}`)) return;
  const r = await post('/api/selftest', {action: 'apply_proposals'});
  const res = r.result || {};
  $('stFull').insertAdjacentHTML('afterbegin', `<div class="${r.ok ? 'ok2' : 'todo'}" style="margin:6px 0">${esc(res.msg || 'not applied')}</div>`);
}
function renderFull(t) {
  const el = $('stFull'), home = $('fullHome');
  if (!el) return;
  if (t.mode === 'full' && t.busy) {
    el.innerHTML = '<div class="small" style="margin:6px 0">Full self-test running without hands: the steps that need you are listed as skipped; nothing is applied until you press Apply.</div>';
    if (home) home.textContent = 'Full self-test running...';
    return;
  }
  const f = t.full;
  if (!f) { el.innerHTML = ''; if (home) home.textContent = 'Not run yet. Steps that need your hands are listed as "skipped: needs you" with the reason.'; return; }
  if (home) home.innerHTML = `<b>Last full self-test ${esc(f.when)}: ${esc(f.overall)}</b> - ${esc(f.msg)}${f.allow_small ? ' (small motions were allowed)' : ' (nothing moved)'} <button onclick="openST()">Results</button>`;
  const cls = v => v.startsWith('SKIPPED') ? 'skipped' : v.toLowerCase();
  el.innerHTML = `<div class="stsec" style="margin:8px 0"><h3 style="margin:0 0 4px">Results: ${esc(f.overall)}</h3><div class="small">${esc(f.msg)}${f.allow_small ? ' Small motions were allowed.' : ' Nothing moved.'}</div>
    <table class="tbl" style="margin-top:6px"><tr><th>result</th><th>step</th><th>measured / reason</th></tr>` +
    f.rows.map(r => `<tr><td><span class="badge ${cls(r.verdict)}">${esc(r.verdict)}</span></td><td>${esc(r.title)}</td><td>${esc(r.msg)}${r.why ? `<br><span class="small">${esc(r.why)}</span>` : ''}</td></tr>`).join('') +
    `</table><h4 style="margin:10px 0 4px">Proposed changes (${f.proposals.length})</h4>` +
    (f.proposals.length
      ? `<table class="tbl"><tr><th>setting</th><th>now</th><th>proposed</th><th>from step</th></tr>` + f.proposals.map(p => `<tr><td>${esc(p.path)}</td><td>${esc(fmtv(p.before))}</td><td>${esc(fmtv(p.after))}</td><td>${esc(p.title)}</td></tr>`).join('') +
        `</table><div class="row" style="margin-top:6px"><button class="go" ${t.busy ? 'disabled' : ''} onclick="stFullApply()">Apply all proposals</button><span class="small">asks once, then writes them like Save fixes</span></div>`
      : '<div class="small">None: nothing needs changing.</div>') + '</div>';
}
// ================================================================ SELF TEST
// All the logic (status, order, dependencies, blocking, proposals, "what to do" text, report) is computed in autonomy/selftest.py; this only draws it.
let stSel = undefined, stCur = null, stLastPrompt = '', stNeedScroll = false, stPromptValue = '', stRenderKey = null;   // stSel: the step whose panel is open under its row (null = none, undefined = not chosen yet)
const ST_MODE = {check: ['reads only', ''], adjust: ['proposes settings', 'acc'], move: ['moves the rover', 'warn']};
const fmtv = v => v == null ? '-' : (typeof v === 'number' ? +v.toFixed(4) : (typeof v === 'object' ? JSON.stringify(v) : String(v)));
function stDeps(x, byId) {
  return x.deps.map(d => { const s = byId[d]; const bad = s && s.status === 'fail'; return `<span class="chip mini ${bad ? 'bad' : (s && s.status === 'pass' ? 'ok' : '')}" title="${esc(s ? s.title : d)}: ${s ? s.status : ''}">needs ${esc(d)}</span>`; }).join('');
}
function stPlot(cv, series) {
  const names = Object.keys(series || {});
  const c = cv.getContext('2d'), W = cv.width = cv.clientWidth * 2, H = cv.height = 220;
  c.clearRect(0, 0, W, H); c.font = '20px sans-serif';
  if (!names.length) { c.fillStyle = '#667'; c.fillText('no live signal for this step yet', 10, 34); return; }
  const cols = ['#4da3ff', '#3ecf8e', '#f5b83d', '#ff5c5c'];
  names.forEach((n, i) => {
    const pts = series[n]; if (pts.length < 2) return;
    const t0 = pts[0][0], t1 = pts[pts.length - 1][0] || t0 + 1; let lo = Math.min(...pts.map(p => p[1])), hi = Math.max(...pts.map(p => p[1])); if (hi - lo < 1e-9) { hi += 1; lo -= 1; }
    c.strokeStyle = cols[i % 4]; c.lineWidth = 3; c.beginPath();
    pts.forEach((p, k) => { const x = 10 + (W - 20) * (p[0] - t0) / Math.max(t1 - t0, 1e-6), y = H - 30 - (H - 60) * (p[1] - lo) / (hi - lo); k ? c.lineTo(x, y) : c.moveTo(x, y); }); c.stroke();
    c.fillStyle = cols[i % 4]; c.fillText(`${n}: ${pts[pts.length - 1][1]}  (${lo.toFixed(3)} .. ${hi.toFixed(3)})`, 10, 24 + i * 24);
  });
}
function acRun() { openST(); stSel = 'auto_check'; stNeedScroll = true; stPost('run', 'auto_check'); }       // it asks for Start before anything moves
const AC_STATE = {ok: ['right', 'pass'], wrong: ['WRONG', 'fail'], warning: ['CHECK', 'warn'], unknown: ['not measured', 'skipped'], off: ['off', 'disabled']};
function acTable(d) {                                                   // result of the automatic check: one line per part, first run -> last run
  if (!d || !d.verdicts) return '';
  const first = d.runs && d.runs.length > 1 ? d.runs[0] : null;
  return `<table class="tbl">${first ? '<tr><th>part</th><th>before</th><th>now</th><th></th></tr>' : ''}` + d.verdicts.map(v => {
    const b = s => { const a = AC_STATE[s] || [s || '-', '']; return `<span class="badge ${a[1]}">${esc(a[0])}</span>`; };
    return `<tr><td>${esc(v.name)}</td>${first ? `<td>${b(first[v.name])}</td>` : ''}<td>${b(v.state)}</td><td>${esc(v.text)}${Object.keys(v.fixes || {}).length ? `<br><b>proposed:</b> ${esc(Object.entries(v.fixes).map(([k, x]) => k + ' = ' + fmtv(x)).join(', '))}` : ''}</td></tr>`;
  }).join('') + '</table>';
}
function stDetail(t, x, byId) {
  const d = x.detail || {};
  const mode = ST_MODE[x.mode] || ST_MODE.check;
  const busy = t.busy;
  const bad = x.status === 'warn' || x.status === 'fail';
  const sec = (title, body) => body ? `<div class="stsec"><b>${title}</b><div>${body}</div></div>` : '';
  let h = `<div class="row"><span class="badge ${x.status}">${x.status}</span><span class="chip mini ${mode[1]}">${mode[0]}</span>${x.quick ? '<span class="chip mini ok">in quick check</span>' : ''}${x.passive ? '<span class="chip mini">shares a capture window</span>' : ''}<span class="chip mini">about ${x.est_s} s</span>${x.ran_at ? `<span class="chip mini">last run ${x.ran_at}, took ${x.dur_s} s</span>` : ''}</div>`;
  if (x.deps.length) h += `<div class="row">${stDeps(x, byId)}</div>`;
  h += sec('What it does', esc(d.does));
  h += sec('What it needs before you start', esc(d.needs));
  const pr = t.prompt && t.prompt.step === x.id ? t.prompt : null;
  if (pr) h += `<div class="prompt stprompt"><div class="small">Action needed for this step</div><div style="margin:4px 0 8px;font-size:15px">${esc(pr.text)}</div>${pr.number ? `<input id="pnum" type="number" step="0.01" placeholder="value" value="${esc(stPromptValue)}" oninput="stPromptValue=this.value"> ` : ''}${pr.options.map((o, i) => `<button class="acc" onclick="answer(${i})">${esc(o)}</button>`).join(' ')}</div>`;
  if (x.id === 'auto_check') h += sec('Result of each part', acTable(x.data));
  h += sec('What it measures', esc(d.measures));
  const lim = (d.limits || []).map(l => `<li>${esc(l)}</li>`).join('');
  const nums = (d.numbers || []).map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(fmtv(v))}</td></tr>`).join('');
  h += sec('Measured against the limits', (lim ? `<ul class="small">${lim}</ul>` : '') + (nums ? `<table>${nums}</table>` : `<span class="small">${x.ran_at ? 'no numbers from the last run' : 'not run yet'}</span>`));
  if (x.msg) h += `<div class="${x.status === 'pass' ? 'ok2' : ''}" style="margin:8px 0;font-size:13.5px"><b>Result:</b> ${esc(x.msg)}</div>`;
  let changes = '';
  if (x.changes && x.changes.length) {
    changes = '<table><tr><th>setting</th><th>before</th><th></th><th>after</th><th></th></tr>' + x.changes.map(c => {
      const st = c.state, gone = st === 'discarded';
      return `<tr><td>${esc(c.path)}</td><td>${esc(fmtv(c.before))}</td><td class="arrow">&rarr;</td><td class="${gone ? 'gone' : ''}">${esc(fmtv(c.after))}</td><td>` +
        (st === 'applied' ? `<button class="acc" onclick="stPost('discard',null,'${c.path}')">Discard</button> <span class="small">applied live</span>` : `<span class="small">${st === 'saved' ? 'saved' : st === 'discarded' ? 'discarded' : 'only proposed (quick check changes nothing)'}</span>`) + '</td></tr>';
    }).join('') + '</table>';
  }
  h += sec('Proposed and why', esc(d.proposes) + changes);
  h += `<div class="${bad ? 'todo' : 'stsec small'}"><b>If it warns or fails</b><br>${esc(d.todo || x.todo || '')}</div>`;
  h += `<canvas id="stCv"></canvas>`;
  h += `<div class="row" style="margin-top:8px"><button onclick="stPost('run','${x.id}')" ${busy ? 'disabled' : ''}>Run this step</button><button onclick="stPost('skip','${x.id}')">Skip</button>${x.feature ? `<button onclick="stPost('disable','${x.id}')">Disable ${x.feature}</button>` : ''}<button onclick="stClick('${x.id}')">Close</button></div>`;
  if (x.data && Object.keys(x.data).length) h += `<details style="margin-top:8px"><summary class="small">all measured values</summary><pre class="small" style="white-space:pre-wrap">${esc(JSON.stringify(x.data, null, 1)).slice(0, 3000)}</pre></details>`;
  return h;
}
// A row click opens its panel under that row; a second click on the same row closes it. The panel follows the step that starts running.
function stClick(id) {
  stSel = stSel === id ? null : id;
  stNeedScroll = !!stSel;
  renderST(S.selftest);
}
function renderST(t) {
  if (!t) return;
  const byId = {}; t.steps.forEach(x => byId[x.id] = x);
  if (t.current && t.current !== stCur) { stCur = t.current; stSel = t.current; stNeedScroll = true; }          // a step started: its panel opens
  if (t.prompt && t.prompt.step && stSel !== t.prompt.step) { stSel = t.prompt.step; stNeedScroll = true; }
  if (stSel && !byId[stSel]) stSel = null;
  // Live samples redraw the plot, but must not replace the step controls on every poll.
  const {series, ...view} = t;
  const renderKey = JSON.stringify([stSel, view]);
  if (renderKey !== stRenderKey) {
    const cnt = k => t.steps.filter(x => x.status === k).length;
    $('stSum').textContent = `${cnt('pass')} pass, ${cnt('warn')} warn, ${cnt('fail')} fail, ${cnt('blocked')} blocked, ${cnt('pending')} to do` + (t.busy ? (t.mode === 'quick' ? ' - quick check running' : ' - running') : '');
    $('steps').innerHTML = t.steps.map(x => {
      const mode = ST_MODE[x.mode] || ST_MODE.check;
      const open = x.id === stSel;
      const row = `<div class="strow ${open ? 'sel' : ''} ${x.status}" onclick="stClick('${x.id}')"><span class="badge ${x.status}">${x.status}</span>
        <div><div class="t">${esc(x.title)}</div><div class="m">${esc((x.msg || x.desc).slice(0, 150))}</div>
        <div class="chips"><span class="chip mini ${mode[1]}">${mode[0]}</span>${x.quick ? '<span class="chip mini">quick</span>' : ''}${stDeps(x, byId)}${x.changes.some(c => c.state === 'applied') ? '<span class="chip mini warn">unsaved change</span>' : ''}</div></div></div>`;
      return row + (open ? `<div class="stdetail stinline" id="stInline">${stDetail(t, x, byId)}</div>` : '');
    }).join('');
    renderFull(t);
    const q = t.quick_result;
    $('stQuick').innerHTML = q ? `<div class="${q.status === 'pass' ? 'ok2' : 'todo'}" style="padding:8px;border-radius:8px;margin:6px 0;background:${q.status === 'pass' ? '#12372a' : '#3d3010'}"><b>Quick check ${q.when}: ${q.status.toUpperCase()}</b> - ${esc(q.msg)}. ${q.steps.filter(s => s.status !== 'pass').map(s => `<br>${esc(s.id)}: ${esc(s.msg)}`).join('')}</div>` : '';
    if (t.busy) $('stHelp').innerHTML = `Running. About ${Math.round(t.est_total_s)} s of rover time left for the steps still to do. <div class="stbar"><i style="width:${Math.round(100 * (1 - t.est_total_s / Math.max(1, t.steps.reduce((a, x) => a + x.est_s, 0))))}%></i></div>`;
    const pr = t.prompt;
    if (pr) { const key = `${pr.step || ''}:${pr.text}`; if (stLastPrompt !== key) { stLastPrompt = key; stPromptValue = ''; openST(); }
      window._opts = pr.options; }
    else { stLastPrompt = ''; stPromptValue = ''; }
    const fx = Object.entries(t.fixes || {}); $('fixes').textContent = fx.length ? 'Pending (applied live, not saved): ' + fx.map(([k, v]) => k + ' = ' + fmtv(v)).join(',  ') : 'No pending fixes'; $('saveBtn').disabled = !fx.length;
    stRenderKey = renderKey;
  }
  const cv = $('stCv'); if (cv && stSel) stPlot(cv, (t.series || {})[stSel]);
  if (stNeedScroll && stSel) {
    stNeedScroll = false;
    requestAnimationFrame(() => { const el = $('stInline'); if (el) el.scrollIntoView({block: 'nearest', behavior: 'smooth'}); });
  }
}
async function stReport() {
  const el = $('stReport'); if (el.style.display === 'block') { el.style.display = 'none'; $('steps').parentElement.style.display = ''; return; }
  const r = await (await fetch('/api/selftest_report')).json();
  const rows = r.steps.map(s => `<tr><td><span class="badge ${s.status}">${s.status}</span></td><td>${esc(s.title)}</td><td>${esc(s.ran_at || '-')}</td><td>${s.dur_s == null ? '-' : s.dur_s + ' s'}</td><td>${esc(s.msg)}${(s.changes || []).map(c => `<br><span class="small">${esc(c.path)}: ${esc(fmtv(c.before))} &rarr; ${esc(fmtv(c.after))} (${c.state})</span>`).join('')}</td></tr>`).join('');
  const ph = r.placeholders.map(p => `<tr><td>${p.measured ? '<span class="badge pass">measured</span>' : '<span class="badge warn">placeholder</span>'}</td><td>${esc(p.path)}</td><td>${esc(fmtv(p.value))}</td><td>${esc(p.measured ? p.when + ' (' + (p.step || '') + ')' : p.note)}</td></tr>`).join('');
  el.innerHTML = `<h3>Calibration report ${esc(r.generated)}</h3><div class="small">${r.placeholders_left} of ${r.placeholders.length} CALIBRATE placeholders are still not measured. <button onclick="window.print()">Print</button> <button onclick="stReport()">Back</button></div>
    <h4>Steps</h4><table class="tbl"><tr><th>result</th><th>step</th><th>when</th><th>took</th><th>outcome and changes</th></tr>${rows}</table>
    <h4>Placeholders in robot.yaml (CALIBRATE)</h4><table class="tbl"><tr><th></th><th>setting</th><th>value now</th><th>measured / what it is</th></tr>${ph}</table>`;
  el.style.display = 'block'; $('steps').parentElement.style.display = 'none';
}
function answer(i) { const n = $('pnum'); const o = window._opts[i]; const value = (o === 'Submit' && n && n.value) ? n.value : o; stPost('answer', null, value); }

// "offline" only when the server does not answer; an error while drawing says so (it used to read "dashboard offline" too, 2026-12-26)
async function tick() {
  let ok = false;
  try { const r = await fetch('/api/state'); S = await r.json(); ok = true; } catch (e) { chip($('cLink'), 'dashboard offline', 'bad'); }
  if (ok) try { render(S); } catch (e) { console.error(e); chip($('cLink'), 'page error: ' + e.message, 'bad'); }
  setTimeout(tick, 300);
}
// Push updates (Server-Sent Events) when the server has /api/stream (the ground station); otherwise (and whenever the stream breaks) the 300 ms polling above.
function startStream() {
  if (!window.EventSource) { tick(); return; }
  let got = false;
  const es = new EventSource('/api/stream');
  es.onmessage = e => { got = true; try { S = JSON.parse(e.data); render(S); } catch (x) { console.error(x); } };
  es.onerror = () => { es.close(); if (got) { chip($('cLink'), 'stream lost, retrying', 'bad'); setTimeout(startStream, 1000); } else tick(); };
}
startStream();
// /#beh opens that tab, /#selftest the self-test. After every script (runs.js, arm.js) has run: opening /#runs or /#log directly threw
// 'R is not defined' / 'catSet before initialization' when this ran at load time (found with headless Chrome, 2026-12-06).
document.addEventListener('DOMContentLoaded', () => { const h = (location.hash || '').slice(1); if (h === 'selftest') openST(); else if (TABS.some(t => t[0] === h)) showTab(h); });
setInterval(() => { if (TAB === 'dash') $('lid').src = '/lidar.png?' + Date.now(); }, 500);

// ================================================================ v5: what it is doing, command chain, ESP traffic, timing
function filtersApply() {
  const bank = ['ekf', 'ukf'].filter(k => $('fB_' + k).checked), chain = $('fChain').value.split(/[ ,]+/).filter(k => k);
  post('/api/filters', {action: 'set', mode: $('fMode').value, kind: $('fKind').value, bank, chain});
}
function renderFilters(s) {
  const f = s.filters, el = $('fTable'); if (!el) return;
  if (!f) { el.innerHTML = '<span class="small">no pose filter</span>'; return; }
  const ae = document.activeElement && document.activeElement.id;
  const ps = $('fPreset');
  if (ps && f.presets && ae !== 'fPreset') {
    const want = f.presets.map(p => p.name).concat(['custom']).join('|');
    if (ps.dataset.k !== want) { ps.innerHTML = f.presets.map(p => `<option value="${esc(p.name)}">${esc(p.label)}</option>`).join('') + '<option value="custom">custom</option>'; ps.dataset.k = want; }
    ps.value = f.preset || 'custom';
  }
  if (!['fMode', 'fKind', 'fChain'].includes(ae)) {
    $('fMode').value = f.mode; $('fKind').value = f.kind; $('fChain').value = (f.chain || []).join(',');
    ['ekf', 'ukf'].forEach(k => { if (document.activeElement !== $('fB_' + k)) $('fB_' + k).checked = (f.bank || []).includes(k); });
  }
  const col = v => v === 'consistent' ? 'ok' : (v === 'collecting' || !v) ? '' : 'bad';
  el.innerHTML = '<table class="tbl"><tr><th>filter</th><th>role</th><th>x, y (m)</th><th>yaw</th><th>std</th><th>err vs tags</th><th>NIS</th><th>verdict</th><th>noise scale</th><th>vs output</th><th></th></tr>' +
    f.members.map(m => `<tr><td><b>${esc(m.name)}</b></td><td>${esc(m.role)}${m.lost ? ' <span class="bad">LOST</span>' : ''}</td><td>${m.x != null ? m.x + ', ' + m.y : '-'}</td><td>${m.yaw_deg ?? '-'}</td><td>${m.std ?? '-'}</td>` +
      `<td>${m.rms_pos_m != null ? m.rms_pos_m + ' m / ' + m.rms_yaw_deg + ' deg (' + m.n + ')' : '-'}</td><td>${m.nis_mean ?? '-'}</td><td class="${col(m.verdict)}">${esc(m.verdict || '-')}</td>` +
      `<td>${m.scale ?? '-'}${m.suggested_scale != null && m.suggested_scale !== m.scale ? ' &rarr; ' + m.suggested_scale : ''}</td><td>${m.dist_to_output_m ?? '-'}</td><td>${m.particles ? m.particles + ' particles, N_eff ' + m.n_eff : ''}</td></tr>`).join('') +
    `</table><div class="small">output: ${esc(f.mode === 'fuse' ? 'fusion' : f.head)}; hand-overs ${f.handovers}; tag fixes in the window: ${f.calibration_samples}</div>`;
}
const esc = t => String(t == null ? '' : t).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
function renderNarr(s) {
  const n = $('narr'), k = s.narrative_key || '';
  $('narrTxt').textContent = s.narrative || '...';
  n.className = 'narr' + (/^(fault|estop|not_found|no_path|link)/.test(k) ? ' bad' : /^(safety|manual|search)/.test(k) ? ' warn' : '');
  $('narrKey').textContent = (s.mission || '') + (s.nav ? '  /  ' + s.nav : '') + (s.watchdog && s.watchdog.critical && s.watchdog.critical.length ? '   WATCHDOG: ' + s.watchdog.critical.join(', ') : '')
    + (s.watchdog && s.watchdog.vision_stalled ? '   vision stalled: tags treated as missing' : '');
  $('narrHist').innerHTML = (s.narrative_hist || []).slice().reverse().map(h => `<div>${h[1]}  <span class="small">(${h[0]} s)</span>  ${esc(h[2])}</div>`).join('') || 'nothing yet';
}
function renderChain(s) {
  const ch = s.chain || {}, n = ch.nav || {}, sf = ch.safety || {}, rp = ch.ramps || {}, mx = ch.mixer || {};
  const f = x => (x == null ? '-' : (+x).toFixed(2)), z = (v, w) => Math.abs(v || 0) < 0.005 && Math.abs(w || 0) < 0.005;
  const diff = (a, b) => Math.abs((a.v || 0) - (b.v || 0)) > 0.01 || Math.abs((a.w || 0) - (b.w || 0)) > 0.01;
  const cls = (a, b) => diff(a, b) ? (z(b.v, b.w) && !z(a.v, a.w) ? 'zero' : 'chg') : '';
  const box = (t, html, c) => `<div class="st ${c || ''}"><b>${t}</b><span>${html}</span></div>`;
  $('chain').innerHTML = box('1 navigator wants', `v ${f(n.v)} m/s &nbsp; w ${f(n.w)} rad/s<br>${esc(n.mode || '')}${n.pwm ? '<br>pivot PWM ' + n.pwm : ''}`)
    + box('2 after safety', `v ${f(sf.v)} &nbsp; w ${f(sf.w)}<br>${esc(sf.limit || 'clear')}${sf.clearance != null ? ' (' + f(sf.clearance) + ' m ahead)' : ''}`, cls(n, sf))
    + box('3 after ramps', `v ${f(rp.v)} &nbsp; w ${f(rp.w)}`, cls(sf, rp))
    + box('4 mixer (PWM)', mx.left == null ? '-' : `left ${mx.left} &nbsp; right ${mx.right}${mx.pivot ? '<br>pivot PWM override' : ''}${mx.raw ? '<br>raw PWM (self-test / tuner)' : ''}${ch.wheels ? '<br>after wheel ramps ' + ch.wheels.join(' / ') : ''}`)
    + box('5 last line sent' + (ch.simulated ? ' (simulated)' : ''), esc(ch.line || '-'));
  $('chainNote').textContent = ch.simulated ? 'simulated: the PWM and DRIVE line the hardware adapter WOULD send' : 'what the navigator wants -> after safety -> after the ramps -> mixer PWM -> the serial line';
}
const TAP = {motor: {ver: 0, ents: new Map(), wall0: 0, stat: null, paused: false}, sensor: {ver: 0, ents: new Map(), wall0: 0, stat: null, paused: false}, sim: false, health: null};
function tapMerge(T, d) {
  if (T.paused) return;
  if (!d) { T.stat = null; return; }
  if (d.reset) { T.ents.clear(); T.ver = 0; }
  d.lines.forEach(e => T.ents.set(e.id, e)); T.ver = d.ver; T.wall0 = d.wall0; T.stat = d;
  for (const k of [...T.ents.keys()]) if (k < d.first_id) T.ents.delete(k);
}
function tapTime(T, e) { const d = new Date((T.wall0 + e.t_last) * 1000); return d.toTimeString().slice(0, 8) + '.' + String(d.getMilliseconds()).padStart(3, '0'); }
function tapHtml(T, n) {
  return [...T.ents.values()].sort((a, b) => a.id - b.id).slice(-n).map(e => `<div class="${e.dir}">${tapTime(T, e)} ${e.dir} ${esc(e.text)}${e.n > 1 ? ` <span class="n">x${e.n}</span>` : ''}</div>`).join('');
}
function tapShow(el, html) { const atEnd = el.scrollTop + el.clientHeight >= el.scrollHeight - 8; el.innerHTML = html; if (atEnd) el.scrollTop = el.scrollHeight; }
function tapStatsText(T, health, motor) {
  const d = T.stat; if (!d) return 'not connected';
  const ch5 = health && health.ch5 != null ? health.ch5 : '-';
  if (!motor) return 'lines/s in ' + (d.rate_rx || 0) + ' &nbsp; out ' + (d.rate_tx || 0) + ' &nbsp; data lines counted (not listed): ' + Object.entries(d.data || {}).map(([k, v]) => `${k} ${v}`).join(', ');
  return `TX ${d.rate_tx}/s &nbsp; RX ${d.rate_rx}/s &nbsp; last ACK ${d.ack_age == null ? '-' : d.ack_age + ' s ago'} &nbsp; seq sent ${d.seq_tx ?? '-'} acked ${d.seq_ack ?? '-'} &nbsp; CH5 ${ch5}`;
}
function tapRender() {
  const M = TAP.motor, S2 = TAP.sensor;
  if (TAB === 'dash') {
    tapShow($('tapMini'), tapHtml(M, 14)); $('tapStats').innerHTML = tapStatsText(M, TAP.health, true);
    chip($('tapMode'), TAP.sim ? 'simulated' : (M.stat ? 'live' : 'not connected'), TAP.sim ? 'warn' : (M.stat ? 'ok' : ''));
  } else if (TAB === 'conn') {
    tapShow($('tapFull'), tapHtml(M, 200)); $('tapStats2').innerHTML = tapStatsText(M, TAP.health, true);
    chip($('tapMode2'), TAP.sim ? 'simulated' : (M.stat ? 'live' : 'not connected'), TAP.sim ? 'warn' : (M.stat ? 'ok' : ''));
    tapShow($('tapSensor'), tapHtml(S2, 200)); $('tapStats3').innerHTML = tapStatsText(S2, null, false);
  }
}
async function tapLoop() {
  if (TAB === 'dash' || TAB === 'conn') {
    try {
      const r = await getj(`/api/traffic?since_motor=${TAP.motor.ver}&since_sensor=${TAP.sensor.ver}`);
      tapMerge(TAP.motor, r.motor); tapMerge(TAP.sensor, r.sensor); TAP.sim = r.simulated; TAP.health = r.health; tapRender();
    } catch (e) {}
  }
  setTimeout(tapLoop, 500);
}
tapLoop();
function tapCopy(which) {
  fetch('/api/traffic.txt?which=' + which).then(r => r.text()).then(t => {
    if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(t).catch(() => tapFallbackCopy(t)); else tapFallbackCopy(t); });
}
function tapFallbackCopy(t) { const a = document.createElement('textarea'); a.value = t; document.body.appendChild(a); a.select(); try { document.execCommand('copy'); } catch (e) {} a.remove(); }
[['tapPause', 'motor'], ['tapPause2', 'motor'], ['tapPause3', 'sensor']].forEach(([id, w]) => { $(id).onclick = () => { const T = TAP[w]; T.paused = !T.paused;
  ['tapPause', 'tapPause2', 'tapPause3'].forEach(i => { if (i.endsWith('3') === (w === 'sensor') ) $(i).textContent = T.paused ? 'Resume' : 'Pause'; }); }; });
[['tapCopy', 'motor'], ['tapCopy2', 'motor'], ['tapCopy3', 'sensor']].forEach(([id, w]) => { $(id).onclick = () => tapCopy(w); });

const TSEC = ['imu', 'odometry', 'filter', 'vision_poll', 'tags', 'lidar', 'slam', 'map', 'depth', 'yolo', 'nav', 'safety', 'publish', 'total', 'tick'];
function renderTimingTbl(s) {
  const tt = s.timing_table || {}, hz = s.control_hz || 20;
  $('timingNote').textContent = `last 10 s, control period ${(1000 / hz).toFixed(1)} ms (${hz} Hz); red = p95 over its budget`;
  $('timingTbl').innerHTML = '<table class="t"><tr><th>section</th><th>median ms</th><th>p95 ms</th><th>max ms</th><th>budget ms</th></tr>' + TSEC.filter(k => tt[k]).map(k => { const r = tt[k];
    return `<tr><td>${k}</td><td>${r.p50}</td><td class="${r.over ? 'over' : ''}">${r.p95}</td><td>${r.max}</td><td>${r.budget}</td></tr>`; }).join('') + '</table>'
    + (s.vworker ? `<div class="small" style="margin-top:6px">vision worker: ${s.vworker.hz} /s, ${s.vworker.ms} ms per frame, dropped ${s.vworker.dropped}; parts ${Object.entries(s.vworker.parts || {}).map(([k, v]) => k + ' ' + v).join(', ')}</div>` : '');
}
const TIMING_SIGS = ['time.imu_ms', 'time.odometry_ms', 'time.filter_ms', 'time.vision_poll_ms', 'time.tags_ms', 'time.lidar_ms', 'time.slam_ms', 'time.map_ms', 'time.depth_ms', 'time.yolo_ms', 'time.nav_ms', 'time.safety_ms',
  'time.total_ms', 'time.tick_ms', 'time.loop_hz', 'time.overruns', 'vision.worker_ms', 'vision.worker_hz', 'vision.dropped', 'camera.fps_actual', 'camera.age_ms', 'imu.rate_hz', 'lidar.scan_hz'];
PRESETS.Timing = TIMING_SIGS;
function presetTiming() { sigSel = new Set(TIMING_SIGS); $('presets').innerHTML = Object.keys(PRESETS).map(k => `<button data-p="${k}">${k}</button>`).join(''); renderSigList(); }
$('presets').innerHTML = Object.keys(PRESETS).map(k => `<button data-p="${k}">${k}</button>`).join('');
function renderRates(s) {
  const fill = (el, ch, cur) => { if (document.activeElement === el) return; const key = ch.join(','); if (el.dataset.k !== key) { el.dataset.k = key; el.innerHTML = ch.map(v => `<option value="${v}">${v}</option>`).join(''); } if (cur != null) { if (![...el.options].some(o => +o.value === +cur)) el.innerHTML += `<option value="${cur}">${cur}</option>`; el.value = cur; } };
  fill($('hzSel'), s.hz_choices || [20, 50, 100, 200], s.control_hz);
  fill($('cmdHzSel'), s.cmd_hz_choices || [20, 50], s.cmd_hz);
  $('cmdHzSel').disabled = s.cmd_hz == null;
  const lp = s.loop || {}; $('hzNote').textContent = `running ${lp.hz || '-'} Hz, tick ${lp.tick_ms ?? '-'} ms, overruns ${lp.overruns ?? 0}`;
}
$('hzSel').onchange = e => cmd('set_hz', +e.target.value);
$('cmdHzSel').onchange = e => cmd('set_cmd_hz', +e.target.value);
$('ovl').onchange = e => cmd('overlay', e.target.checked);
function renderCamInfo(s) {
  const c = ((s.health || {}).camera) || {}, a = c.actual || {};
  $('camInfo').textContent = `${(s.camera_size || []).join('x')}  hfov ${s.camera_hfov_deg} deg  ${s.camera_note || ''}  ` + (c.connected ? `| ${c.backend || c.kind || ''} ${a.fourcc || ''} ${a.width || ''}x${a.height || ''}  delivers ${c.fps ?? '-'} fps (asked ${c.requested_fps ?? '-'})  decode ${c.decode_ms ?? '-'} ms` : '');
  if (document.activeElement !== $('ovl')) $('ovl').checked = !!s.overlay;
  if (c.connected && $('camDeliv')) $('camDeliv').textContent = `now: ${c.backend || c.kind} ${a.fourcc || ''} ${a.width || ''}x${a.height || ''}, delivers ${c.fps ?? '-'} fps (asked ${c.requested_fps ?? '-'}), JPEG decode ${c.decode_ms ?? '-'} ms` + (c.diagnosis ? ' | ' + c.diagnosis : '');
}
function camSetup() { const [w, h] = $('camSize').value.split('x').map(Number); post('/api/cmd', {name: 'camera_setup', arg: {backend: $('camBackend').value, width: w, height: h, fps: +$('camFps').value}}); }

// ================================================================ Behaviour tab: the two state machines, thresholds, mission plan
const B = {fsm: null, plan: [], dirty: false, undoS: [], redoS: [], sel: -1, selEdge: null, selNode: null, errs: [], changed: new Set(), last: ''};
B.snap = () => JSON.stringify(B.plan);
B.edit = fn => { B.undoS.push(B.snap()); if (B.undoS.length > 60) B.undoS.shift(); B.redoS = []; fn(); B.dirty = true; B.errs = []; B.renderAll(); };
B.undo = () => { if (!B.undoS.length) return; B.redoS.push(B.snap()); B.plan = JSON.parse(B.undoS.pop()); B.dirty = true; B.renderAll(); };
B.redo = () => { if (!B.redoS.length) return; B.undoS.push(B.snap()); B.plan = JSON.parse(B.redoS.pop()); B.dirty = true; B.renderAll(); };
// Poll with a cursor: the server keeps every state change (timeline, 200 entries) and sends the ones after `B.cursor`, so nothing that
// happens between two polls is lost. The entries are replayed in order, one after the other, as the highlight of the diagrams.
B.tl = []; B.cursor = 0; B.epoch = 0; B.queue = []; B.shown = {nav: null, mission: null}; B.flash = {nav: null, mission: null};
B.pin = null; B.replay = true; B.pumping = false; B.settle = 0;
B.poll = async () => {
  try {
    const f = await getj(`/api/fsm?since=${B.cursor}&epoch=${B.epoch}`);
    if (f.timeline.epoch !== B.epoch) { B.epoch = f.timeline.epoch; B.tl = []; B.queue = []; B.cursor = 0; B.shown = {nav: null, mission: null}; B.flash = {nav: null, mission: null}; B.pin = null; }
    f.timeline.entries.forEach(e => { if (e.seq > B.cursor) { B.tl.push(e); B.queue.push(e); B.cursor = e.seq; } });
    if (B.tl.length > f.timeline.max) B.tl.splice(0, B.tl.length - f.timeline.max);
    if (B.queue.length > 80) B.queue.splice(0, B.queue.length - 80);
    B.fsm = f; if (!B.dirty) B.plan = JSON.parse(JSON.stringify(f.plan.steps));
    B.pump(); B.render();
  } catch (e) { console.error('behaviour poll', e); }
};
(async function behLoop() { if (TAB === 'beh') await B.poll(); setTimeout(behLoop, 300); })();
// replay: every recorded change becomes the highlight for a short moment, in order; when the queue is empty the live state shows again
B.pump = () => {
  if (B.pumping || !B.queue.length) return;
  if (!B.replay) { B.queue.forEach(e => { B.shown[e.which] = e.to; B.flash[e.which] = e; }); B.queue = []; B.settle = Date.now() + 900; return; }
  B.pumping = true;
  const step = () => {
    const e = B.queue.shift();
    if (!e) { B.pumping = false; B.settle = Date.now() + 700; B.render(); return; }
    B.shown[e.which] = e.to; B.flash[e.which] = e;
    B.render();
    setTimeout(step, Math.max(110, Math.min(450, 2600 / (B.queue.length + 1))));
  };
  step();
};
// what the diagrams highlight now: a pinned timeline entry, else the replay, else the live state
B.view = () => {
  const L = B.fsm.live, pe = B.pin != null ? B.tl.find(e => e.seq === B.pin) : null;
  if (pe) { const v = {nav: L.nav_node, mission: L.mission_state, flash: {nav: null, mission: null}}; v[pe.which] = pe.to; v.flash[pe.which] = pe; return v; }
  const replaying = B.pumping || Date.now() < B.settle;
  return {nav: replaying && B.shown.nav ? B.shown.nav : L.nav_node, mission: replaying && B.shown.mission ? B.shown.mission : L.mission_state,
          flash: replaying ? B.flash : {nav: null, mission: null}};
};
const SVGNS = 'http://www.w3.org/2000/svg';
B.stepNodes = () => {
  const n = B.plan.length, cols = Math.min(Math.max(n, 1), 4), W = 210, H = 54, GX = 50, GY = 62, X0 = 24, Y0 = 34;
  return B.plan.map((st, i) => ({i, x: X0 + (i % cols) * (W + GX), y: Y0 + Math.floor(i / cols) * (H + GY), w: W, h: H, st})).concat([]);
};
B.stepText = (st, i) => {
  const t = st.target != null ? (typeof st.target === 'string' ? 'point ' + String(st.target).replace('p:', '') : 'tag ' + st.target) : '';
  return `${i + 1}. ` + (st.kind === 'goto' ? 'go to ' + t : st.kind === 'pause' ? `pause ${st.pause_s ?? '(default)'} s` : st.kind + (t ? ' at ' + t : ''));
};
B.renderMission = () => {
  const f = B.fsm; if (!f) return; const L = f.live, V = B.view(), nodes = B.stepNodes(), svg = $('svgM'), cols = Math.min(Math.max(nodes.length, 1), 4), rows = Math.ceil(Math.max(nodes.length, 1) / cols);
  const sideY = 34 + rows * 116 + 6, H = sideY + 70, W = 1000;
  svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
  const stepStates = ['GOTO', 'PAUSE', 'EXC_ARM_DOWN', 'EXC_ADVANCE', 'EXC_ARM_UP', 'EXC_RETREAT', 'SETTLE', 'DUMP'];
  const onStep = stepStates.includes(V.mission), errIdx = new Set((B.errs || []).filter(e => e.index >= 0).map(e => e.index));
  const flash = V.flash.mission ? [V.flash.mission] : [];
  let g = '<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="#8c99a8"/></marker></defs>';
  nodes.forEach((a, k) => { const b = nodes[k + 1]; if (!b) return; const fl = flash.length && L.step === b.i && onStep;
    if (b.y === a.y) g += `<line class="edge ${fl ? 'flash' : ''}" x1="${a.x + a.w}" y1="${a.y + a.h / 2}" x2="${b.x}" y2="${b.y + b.h / 2}" marker-end="url(#ah)"/>`;
    else g += `<path class="edge ${fl ? 'flash' : ''}" d="M${a.x + a.w / 2} ${a.y + a.h} V${a.y + a.h + 20} H${b.x + b.w / 2} V${b.y}" marker-end="url(#ah)"/>`; });
  nodes.forEach(n => { const cur = onStep && L.running && n.i === L.step, done = (V.mission === 'DONE') || (L.running || onStep) && n.i < L.step && V.mission !== 'STOPPED';
    g += `<g class="node ${cur ? 'cur' : ''} ${done ? 'done' : ''} ${B.sel === n.i ? 'sel' : ''} ${errIdx.has(n.i) ? 'err' : ''}" data-i="${n.i}"><rect x="${n.x}" y="${n.y}" width="${n.w}" height="${n.h}" rx="9"/>`
      + `<text x="${n.x + 10}" y="${n.y + 22}" style="font-weight:600">${esc(B.stepText(n.st, n.i).slice(0, 30))}</text><text x="${n.x + 10}" y="${n.y + 40}" style="fill:#8c99a8">${cur ? esc(V.mission) : esc(n.st.kind)}</text></g>`; });
  const side = ['STOPPED', 'MANUAL', 'RECOVER_ARM', 'FAULT', 'DONE'], sw = 170;
  side.forEach((n, k) => { const x = 24 + k * (sw + 18), cur = V.mission === n || (n === 'MANUAL' && V.mission === 'MANUAL');
    g += `<g class="node side ${cur ? 'cur' : ''}"><rect x="${x}" y="${sideY}" width="${sw}" height="40" rx="9"/><text x="${x + 10}" y="${sideY + 25}">${n}${n === 'FAULT' && cur && L.reason ? '' : ''}</text></g>`; });
  g += `<text class="grp" x="24" y="${sideY - 8}">fixed states</text>`;
  svg.innerHTML = g;
  chip($('behMState'), L.mission_state + (L.running ? ' (running)' : ''), L.mission_state === 'FAULT' ? 'bad' : L.running ? 'acc' : '');
  $('behMNote').textContent = (f.mission.note || '') + (f.plan.error ? '  Plan problem: ' + f.plan.error : '') + (L.mission_state === 'FAULT' ? '  FAULT: ' + L.reason : '');
};
// ---------------------------------------------------------------- drawing helpers (SVG made from the spec of the server)
const NW = 124, NH = 44;
const GROUP_NAMES = {'@ANY': 'any state', '@SEARCH': 'any search state', '@APPROACH': 'any approach state', '@RUNNING': 'any running state'};
B.fill = (t, v) => String(t).replace(/\{([^}]+)\}/g, (m, p) => v[p] == null ? '?' : v[p]);
B.frmText = e => (Array.isArray(e.frm) ? e.frm : [e.frm]).map(x => GROUP_NAMES[x] || x).join(', ');
B.toText = e => (Array.isArray(e.to) ? e.to : [e.to]).map(x => GROUP_NAMES[x] || x).join(', ');
B.border = (c, tx, ty) => {                                  // point on the border of box c (x, y, w, h) on the way to (tx, ty)
  const dx = tx - c.x, dy = ty - c.y; if (!dx && !dy) return [c.x, c.y];
  const k = Math.min(dx ? (c.w / 2) / Math.abs(dx) : 1e9, dy ? (c.h / 2) / Math.abs(dy) : 1e9); return [c.x + dx * k, c.y + dy * k];
};
B.arrowPath = (A, T, bend) => {                              // quadratic arrow from the border of A to the border of T; bend moves the middle sideways
  const mx = (A.x + T.x) / 2, my = (A.y + T.y) / 2, nx = -(T.y - A.y), ny = T.x - A.x, nl = Math.hypot(nx, ny) || 1;
  const cx = mx + nx / nl * bend, cy = my + ny / nl * bend, [x1, y1] = B.border(A, cx, cy), [x2, y2] = B.border(T, cx, cy);
  return {d: `M${x1.toFixed(1)} ${y1.toFixed(1)} Q${cx.toFixed(1)} ${cy.toFixed(1)} ${x2.toFixed(1)} ${y2.toFixed(1)}`,
          mx: 0.25 * x1 + 0.5 * cx + 0.25 * x2, my: 0.25 * y1 + 0.5 * cy + 0.25 * y2};
};
B.edgeNo = (e, list) => list.indexOf(e) + 1;
// arrows of a diagram: map every (frm, to) pair of every edge through `at(id, role)` (a drawn box or null), one arrow per distinct pair of boxes
B.collect = (edges, at, skipKinds) => {
  const out = new Map();
  edges.forEach(e => {
    if (skipKinds.includes(e.kind)) return;
    e.pairs.forEach(([a, b]) => {
      const A = at(a, 'from'), T = at(b, 'to'); if (!A || !T || A.id === T.id) return;
      const k = A.id + '>' + T.id; if (!out.has(k)) out.set(k, {k, A, T, edges: [], kind: e.kind}); out.get(k).edges.push(e);
    });
  });
  return out;
};
B.drawArrows = (arrows, marker, o) => {
  let g = '';
  arrows.forEach(a => {
    const opp = arrows.has(a.T.id + '>' + a.A.id), row = Math.abs(a.A.y - a.T.y) < 10, dx = Math.abs(a.A.x - a.T.x);
    let bend = a.A.bend ?? a.T.bend ?? 0;
    if (!bend) bend = row && dx > 200 ? -(26 + 0.07 * dx) : (opp ? -22 : 0);
    let p;
    if (a.A.fixed || a.T.fixed) p = B.fixedPath(a, opp);
    else p = B.arrowPath(a.A, a.T, bend);
    const sel = a.edges.some(e => e.id === B.selEdge), fl = o.flash && o.flash(a), first = a.edges[0], no = B.edgeNo(first, o.edges);
    g += `<path class="edge ${fl ? 'flash' : ''} ${sel ? 'sel' : ''} ${a.kind === 'unreachable' ? 'dead' : ''} ${a.kind === 'to_search' ? 'fault' : ''}" d="${p.d}" marker-end="url(#${marker})"/>`
      + `<g class="badge ${sel ? 'sel' : ''}" data-e="${first.id}"><title>${esc(a.edges.map(e => B.fill(e.label, B.fsm.values)).join('\n'))}</title><circle cx="${p.mx.toFixed(1)}" cy="${p.my.toFixed(1)}" r="9"/><text x="${p.mx.toFixed(1)}" y="${(p.my + 3.5).toFixed(1)}" text-anchor="middle">${no}</text></g>`;
  });
  return g;
};
// an arrow to / from a big box (the SEARCH frame): straight, attached at the x of the other box so that it does not cross the others
B.fixedPath = (a, opp) => {
  const F = a.A.fixed ? a.A : a.T, O = a.A.fixed ? a.T : a.A, out = a.A.fixed, sh = opp ? (out ? 9 : -9) : 0;
  const side = O.y < F.y - F.h / 2 ? 'top' : O.y > F.y + F.h / 2 ? 'bottom' : 'side';
  if (side === 'side') { const y = Math.min(Math.max(O.y, F.y - F.h / 2 + 12), F.y + F.h / 2 - 12), xf = O.x > F.x ? F.x + F.w / 2 : F.x - F.w / 2, [xo, yo] = B.border(O, xf, y);
    const s = out ? [xf, y] : [xo, yo], t = out ? [xo, yo] : [xf, y]; return {d: `M${s[0]} ${s[1]} L${t[0]} ${t[1]}`, mx: (s[0] + t[0]) / 2, my: (s[1] + t[1]) / 2 - 9}; }
  const above = side === 'top', yf = above ? F.y - F.h / 2 : F.y + F.h / 2, xf = Math.min(Math.max(O.x, F.x - F.w / 2 + 25), F.x + F.w / 2 - 25) + sh, [xo, yo] = B.border(O, xf, yf);
  const s = out ? [xf, yf] : [xo, yo], t = out ? [xo, yo] : [xf, yf]; return {d: `M${s[0]} ${s[1]} L${t[0]} ${t[1]}`, mx: (s[0] + t[0]) / 2, my: (s[1] + t[1]) / 2};
};
B.nodeG = (n, b, cls, label) => `<g class="node ${cls}" data-n="${n.id}"><title>${esc(n.desc || '')}</title><rect x="${b.x - b.w / 2}" y="${b.y - b.h / 2}" width="${b.w}" height="${b.h}" rx="${b.h < 36 ? 8 : 10}"/>`
  + `<text x="${b.x}" y="${b.y + 4}" text-anchor="middle" style="font-weight:600">${esc(label || n.label)}</text></g>`;
B.defs = id => `<defs><marker id="${id}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="#8c99a8"/></marker></defs>`;
B.flashKey = (fl, map) => fl ? map(fl.frm) + '>' + map(fl.to) : null;

// ---------------------------------------------------------------- the navigator overview: approach states, end states, and the SEARCH box with its states as chips
const OV_SEARCH = {id: '@S', x: 410, y: 460, w: 760, h: 200, fixed: true};
B.renderNav = () => {
  const f = B.fsm; if (!f) return; const N = f.nav, L = f.live, V = B.view(), byId = {}; N.nodes.forEach(n => byId[n.id] = n);
  const inSearch = id => (byId[id] || {}).group === 'search';
  const at = id => { if (inSearch(id)) return OV_SEARCH; const n = byId[id]; return n && n.x != null ? {id, x: n.x, y: n.y, w: NW, h: NH} : null; };
  const arrows = B.collect(N.edges, at, ['any', 'guard']);
  const fl = V.flash.nav, fk = fl ? (at(fl.frm) || {}).id + '>' + (at(fl.to) || {}).id : null;
  let g = B.defs('ahN') + '<text class="grp" x="14" y="22">approach</text>';
  g += `<rect class="sbox ${inSearch(V.nav) ? 'cur' : ''}" x="${OV_SEARCH.x - OV_SEARCH.w / 2}" y="${OV_SEARCH.y - OV_SEARCH.h / 2}" width="${OV_SEARCH.w}" height="${OV_SEARCH.h}" rx="12"/>`
    + `<text class="grp" x="${OV_SEARCH.x - OV_SEARCH.w / 2 + 14}" y="${OV_SEARCH.y - OV_SEARCH.h / 2 + 22}">search: the target is not usable (details in the search diagram below)</text>`;
  g += B.drawArrows(arrows, 'ahN', {flash: a => a.k === fk, edges: N.edges});
  N.nodes.forEach(n => { if (n.x == null) return; const cur = n.id === V.nav, sel = B.selNode === n.id;
    g += B.nodeG(n, {x: n.x, y: n.y, w: NW, h: NH}, `${n.group} ${cur ? 'cur' : ''} ${sel ? 'sel' : ''}`); });
  // the states of the search as chips inside the box (every state is drawn, the current one is lit)
  const chips = N.nodes.filter(n => n.group === 'search'), cw = 172, ch = 30, x0 = OV_SEARCH.x - OV_SEARCH.w / 2 + 16, y0 = OV_SEARCH.y - OV_SEARCH.h / 2 + 38;
  chips.forEach((n, i) => { const x = x0 + (i % 4) * (cw + 10) + cw / 2, y = y0 + Math.floor(i / 4) * (ch + 10) + ch / 2, cur = n.id === V.nav, sel = B.selNode === n.id;
    g += B.nodeG(n, {x, y, w: cw, h: ch}, `search ${cur ? 'cur' : ''} ${sel ? 'sel' : ''}`, n.label); });
  const gz = (L.nav.gauges || []).reduce((m, q) => (m[q.id] = q, m), {}), s = L.nav;
  const line = (i, t) => `<text class="sline" x="${x0}" y="${y0 + 2 * (ch + 10) + 16 + i * 17}">${esc(t)}</text>`;
  g += line(0, `looked around ${fmt(gz.swept && gz.swept.value, 0)} of ${fmt(gz.swept && gz.swept.max, 0)} deg   |   turning at this spot ${fmt(gz.spin && gz.spin.value, 0)} of ${fmt(gz.spin && gz.spin.max, 0)} deg   |   recoveries ${gz.recov ? gz.recov.text : '-'}`)
    + line(1, `search time ${fmt(gz.time && gz.time.value, 0)} s   (${gz.time ? gz.time.text : ''})   |   ${s.spot ? (s.spot.going ? 'going to: ' : 'next spot: ') + (s.spot.kind || '') + ' ' + s.spot.why : 'no spot planned yet'}`);
  g += `<text class="note" x="990" y="172" text-anchor="end">from any state: a new target gives START</text><text class="note" x="990" y="396" text-anchor="end">TURN_FAULT: from every pivot (turn guard)</text>`;
  const svg = $('svgN'); svg.innerHTML = g;
  const cn = byId[V.nav]; chip($('behNState'), (V.nav || '-') + (L.target != null ? '  target ' + L.target : ''), L.running ? 'acc' : '');
  const last = B.tl.filter(e => e.which === 'nav').slice(-1)[0];
  $('behNNote').innerHTML = esc(N.note) + (cn ? `<div class="now"><b>Now: ${esc(cn.label)}.</b> ${esc(cn.desc)}${last && last.to === V.nav ? ` <i>Why: ${esc(last.why)}</i>` : ''}</div>` : '');
  let list = '';
  N.edges.forEach((e, k) => { const sel = B.selEdge === e.id;
    list += `<div class="${sel ? 'sel' : ''} ${e.kind === 'unreachable' ? 'dead' : ''}" data-e="${e.id}"><b>${k + 1}.</b> ${esc(B.frmText(e))} &rarr; ${esc(B.toText(e))}: ${esc(B.fill(e.label, f.values))}</div>`; });
  $('edgeList').innerHTML = list;
};

// ---------------------------------------------------------------- the search sub-diagram with live values
const SV_ENTRY = {id: 'ENTRY', x: 500, y: 34, w: 330, h: 32, label: 'target not usable: from START / the approach', pill: true, bend: 0};
const SV_PILLS = {P_AP: {id: 'P_AP', x: 935, y: 215, w: 110, h: 44, label: 'back to the approach', pill: true, ids: ['VISUAL', 'MAP', 'ALIGN', 'ARRIVED', 'AVOID', 'ESCAPE']},
                  P_NF: {id: 'P_NF', x: 935, y: 345, w: 110, h: 36, label: 'NOT_FOUND', pill: true, ids: ['NOT_FOUND']},
                  P_TF: {id: 'P_TF', x: 935, y: 440, w: 110, h: 36, label: 'TURN_FAULT', pill: true, ids: ['TURN_FAULT']}};
const SV_FRAME = {id: 'FRAME', x: 440, y: 280, w: 830, h: 430, fixed: true};
B.renderSearch = () => {
  const f = B.fsm; if (!f) return; const N = f.nav, L = f.live, V = B.view(), byId = {}; N.nodes.forEach(n => byId[n.id] = n);
  const inSearch = id => (byId[id] || {}).group === 'search', sub = id => { const n = byId[id]; return {id, x: n.sx, y: n.sy, w: 128, h: 46}; };
  const at = (id, role) => {
    if (inSearch(id)) return sub(id);
    if (role === 'from') return ['START', 'VISUAL', 'MAP', 'BLIND', 'ALIGN', 'AVOID', 'ESCAPE'].includes(id) ? SV_ENTRY : null;
    return Object.values(SV_PILLS).find(p => p.ids.includes(id)) || null;
  };
  // an arrow that leaves the search is drawn from the frame (it can start in any search state)
  const edges = N.edges.map(e => e), arrows = new Map();
  B.collect(edges, (id, role) => at(id, role), ['any', 'guard']).forEach((a, k) => {
    if (a.A.pill && a.T.pill) return;
    if (inSearch(a.A.id) && a.T.pill) { const fa = Object.assign({}, SV_FRAME, {y: a.T.y}); const key = 'FRAME>' + a.T.id; if (!arrows.has(key)) arrows.set(key, {k: key, A: fa, T: a.T, edges: [], kind: a.kind}); arrows.get(key).edges.push(...a.edges); }
    else arrows.set(k, a);
  });
  const fl = V.flash.nav;
  const flk = fl ? (inSearch(fl.frm) && !inSearch(fl.to) ? 'FRAME>' + (at(fl.to, 'to') || {}).id : (at(fl.frm, 'from') || {id: fl.frm}).id + '>' + (at(fl.to, 'to') || {id: fl.to}).id) : null;
  const flkIn = fl ? ((inSearch(fl.frm) ? fl.frm : (at(fl.frm, 'from') || {}).id) + '>' + (inSearch(fl.to) ? fl.to : (at(fl.to, 'to') || {}).id)) : null;
  let g = B.defs('ahR') + `<rect class="sbox ${inSearch(V.nav) ? 'cur' : ''}" x="${SV_FRAME.x - SV_FRAME.w / 2}" y="${SV_FRAME.y - SV_FRAME.h / 2}" width="${SV_FRAME.w}" height="${SV_FRAME.h}" rx="14"/>`;
  g += B.drawArrows(arrows, 'ahR', {flash: a => a.k === flk || a.k === flkIn, edges: N.edges});
  [SV_ENTRY].concat(Object.values(SV_PILLS)).forEach(p => { const cur = p.ids ? p.ids.includes(V.nav) : ['START', 'VISUAL', 'MAP', 'BLIND', 'ALIGN', 'AVOID'].includes(V.nav) && false;
    g += `<g class="node pill ${cur ? 'cur' : ''}"><rect x="${p.x - p.w / 2}" y="${p.y - p.h / 2}" width="${p.w}" height="${p.h}" rx="16"/><text x="${p.x}" y="${p.y + 4}" text-anchor="middle" style="font-size:11px">${esc(p.label)}</text></g>`; });
  N.nodes.filter(n => n.group === 'search').forEach(n => { const cur = n.id === V.nav, sel = B.selNode === n.id; g += B.nodeG(n, sub(n.id), `search ${cur ? 'cur' : ''} ${sel ? 'sel' : ''}`); });
  $('svgR').innerHTML = g;
  const gz = L.nav.gauges.filter(q => q.group === 'search');
  $('gSearch').innerHTML = gz.map(q => B.gaugeHtml(q, V.nav)).join('');
  // the chosen spot, its kind and reason, and the order the recoveries are tried in
  const s = L.nav, sp = s.spot, pl = s.planner || {}, tried = s.tried || {};
  const stepMove = V.nav === 'MOVE_TURN' || V.nav === 'RECOVER_MOVE';
  $('spotBox').innerHTML = `<div><b>Recovery order</b> (tried top to bottom after a failed look-around): ` + (s.order || []).map(o => `<span class="pill2 ${tried[o] ? 'used' : ''}" title="${tried[o] ? 'already used on this leg' : ''}">${esc(o)}</span>`).join(' ') + '</div>'
    + `<div style="margin-top:4px">` + (stepMove ? `<b>Now: step_move</b> (no spot was available): turn, then move a short way, then look again.`
      : sp ? `<b>${sp.going ? 'Driving to' : 'Next spot if this look-around fails'}:</b> <span class="pill2 on">${esc(sp.kind || '?')}</span> ${esc(sp.why)} at (${sp.x}, ${sp.y}), ${sp.dist} m`
        : `<b>No spot planned yet.</b> The first recovery picks one in the order above.`) + '</div>'
    + (pl.kind ? `<div class="small">last planner result: ${esc(pl.kind)} (${Object.entries(pl).filter(([k]) => !['kind', 'x', 'y'].includes(k)).map(([k, v]) => k + ' ' + v).join(', ')})</div>` : '');
};
B.gaugeHtml = (q, node) => {
  const act = (q.nodes || []).includes(node), mx = q.max, pct = mx ? Math.max(0, Math.min(100, 100 * (q.value || 0) / mx)) : 0;
  const marks = (q.marks || []).filter(m => mx && m[0] > 0 && m[0] <= mx * 1.0001).map(m => `<u style="left:${Math.min(100, 100 * m[0] / mx)}%" title="${esc(m[1])} ${m[0]}"></u>`).join('');
  const legend = (q.marks || []).filter(m => m[0] > 0).map(m => `${esc(m[1])} ${m[0]}`).join(' | ');
  return `<div class="gz ${act ? 'act' : ''} ${q.alert ? 'alert' : ''}"><div class="gl"><span>${esc(q.label)}</span><b>${q.value == null ? '-' : fmt(q.value, q.unit === 'deg' || q.unit === '' ? 0 : 2)} ${esc(q.unit || '')}${mx ? ` / ${fmt(mx, q.unit === 'deg' || q.unit === '' ? 0 : 1)}` : ''}</b></div>`
    + `<div class="gb"><i style="width:${pct}%"></i>${marks}</div><div class="gt">${esc(q.text || '')}${legend ? `<span class="lg"> ${legend}</span>` : ''}</div></div>`;
};

// ---------------------------------------------------------------- the approach / align decision, step by step, with live values
B.renderFlow = () => {
  const f = B.fsm; if (!f) return; const L = f.live, V = B.view(), cur = V.nav, gz = L.nav.gauges.reduce((m, q) => (m[q.id] = q, m), {}), v = f.values;
  const near = ['VISUAL', 'MAP', 'BLIND'].includes(cur), search = f.nav.nodes.some(n => n.id === cur && n.group === 'search');
  const active = (st, br) => {
    if (br.node === 'SEARCH') return search;
    if (br.node === 'PIVOT') return near && !!L.nav.pivoting;
    if (br.node === 'DRIVE') return near && !L.nav.pivoting;
    if (br.node === null) return st.id === 'avoid' ? ['VISUAL', 'MAP', 'BLIND', 'ALIGN'].includes(cur) : near;
    return br.node === cur;
  };
  $('flowBox').innerHTML = f.nav.flow.map(st => `<div class="fstep"><div class="ft">${esc(st.title)}</div><div class="small">${esc(st.text)}</div>`
    + `<div class="fbr">${st.branches.map(br => `<span class="pill2 ${active(st, br) ? 'on' : ''}" ${br.node && f.nav.nodes.some(n => n.id === br.node) ? `data-n="${br.node}"` : ''}>${br.node && !['SEARCH', 'PIVOT', 'DRIVE'].includes(br.node) ? '<b>' + br.node + '</b> ' : br.node ? '<b>' + br.node + '</b> ' : ''}${esc(br.text)}</span>`).join('')}</div>`
    + `<div class="gz-grid">${st.gauges.map(id => gz[id] ? B.gaugeHtml(gz[id], cur) : '').join('')}</div></div>`).join('');
  const g = L.nav.fault; $('flowNote').textContent = g ? 'TURN_FAULT: ' + g : '';
};

// ---------------------------------------------------------------- the mission states
B.renderMStates = () => {
  const f = B.fsm; if (!f) return; const S = f.mission.states, V = B.view(), byId = {}; S.nodes.forEach(n => byId[n.id] = n);
  const at = id => { const n = byId[id]; return n ? {id, x: n.x, y: n.y, w: n.kind === 'virtual' ? 96 : 128, h: 40} : null; };
  const arrows = B.collect(S.edges, at, ['any']);
  const fl = V.flash.mission, fk = fl ? fl.frm + '>' + fl.to : null, via = fl && fl.edges && fl.edges.length === 2;
  let g = B.defs('ahS');
  g += B.drawArrows(arrows, 'ahS', {flash: a => a.k === fk || (via && a.k === fl.frm + '>ENTER_STEP') || (via && a.k === 'ENTER_STEP>' + fl.to), edges: S.edges});
  S.nodes.forEach(n => { const b = at(n.id), cur = n.id === V.mission; g += `<g class="node ${n.kind} ${cur ? 'cur' : ''}" data-m="${n.id}"><title>${esc(n.desc)}</title><rect x="${b.x - b.w / 2}" y="${b.y - 20}" width="${b.w}" height="40" rx="${n.kind === 'virtual' ? 20 : 9}"/><text x="${b.x}" y="${b.y + 4}" text-anchor="middle" style="font-weight:600">${esc(n.label)}</text></g>`; });
  g += '<text class="note" x="500" y="318">from every running state: CH5 on manual gives MANUAL; any failure gives FAULT; Stop gives STOPPED</text>';
  $('svgS').innerHTML = g;
};

// ---------------------------------------------------------------- the transition timeline
B.renderTl = () => {
  const f = B.fsm; if (!f) return;
  const rows = B.tl.slice().reverse().map(e => `<div class="tle ${e.edges.length ? '' : 'jump'} ${B.pin === e.seq ? 'pin' : ''} ${(B.flash[e.which] || {}).seq === e.seq && (B.pumping || Date.now() < B.settle) ? 'now' : ''}" data-seq="${e.seq}">`
    + `<span class="tt">${e.t.toFixed(1)} s</span><span class="tw ${e.which}">${e.which === 'nav' ? 'nav' : 'mission'}</span><b>${esc(e.frm)}</b> &rarr; <b>${esc(e.to)}</b> <span class="small">${esc(e.why)}</span>${e.edges.length ? '' : ' <span class="errtxt">not an edge of the diagram</span>'}</div>`).join('');
  const el = $('tlBox'); if (el.dataset.n !== String(B.cursor) + ':' + B.pin) { el.innerHTML = rows || '<div class="small">no state change yet</div>'; el.dataset.n = String(B.cursor) + ':' + B.pin; }
  $('tlNote').textContent = `${B.tl.length} of the last ${f.timeline.max} state changes` + (f.timeline.lost ? ` (${f.timeline.lost} older ones were dropped)` : '') + (B.queue.length ? `, replaying ${B.queue.length} ...` : '') + (B.pin != null ? '  | pinned: click it again or Live to go back' : '');
};
B.tlClick = seq => {
  B.pin = B.pin === seq ? null : seq; const e = B.tl.find(x => x.seq === B.pin);
  if (e && e.edges.length) { B.selEdge = e.edges[0]; B.selNode = null; } B.render();
};
B.live = () => { B.pin = null; B.queue = []; B.settle = 0; B.render(); };
B.edgeById = id => { const f = B.fsm; return f.nav.edges.find(x => x.id === id) || f.mission.states.edges.find(x => x.id === id); };
B.renderThr = () => {
  const f = B.fsm; if (!f) return; let paths = [], head = '', extra = '';
  if (B.selEdge) { const e = B.edgeById(B.selEdge); if (e) { paths = e.params; head = `<b>${esc(B.frmText(e))} &rarr; ${esc(B.toText(e))}</b>: ${esc(B.fill(e.label, f.values))}`; if (e.kind === 'unreachable') head += ' <i class="errtxt">(not reachable at the moment)</i>'; } }
  else if (B.selNode) {
    const n = f.nav.nodes.find(x => x.id === B.selNode) || f.mission.states.nodes.find(x => x.id === B.selNode);
    if (n) {
      const edges = f.nav.nodes.some(x => x.id === n.id) ? f.nav.edges : f.mission.states.edges;
      const inc = edges.filter(e => e.kind !== 'any' && e.pairs.some(p => p[1] === n.id)), out = edges.filter(e => e.kind !== 'any' && e.pairs.some(p => p[0] === n.id));
      const anyIn = edges.filter(e => e.kind === 'any' && (e.to === n.id));
      const s = new Set(); inc.concat(out).forEach(e => e.params.forEach(p => s.add(p))); paths = [...s];
      head = `<b>${esc(n.label)}</b>: ${esc(n.desc)}`;
      const li = (e, dir) => `<div class="small" data-e="${e.id}" style="cursor:pointer">${dir === 'in' ? esc(B.frmText(e)) + ' &rarr; here' : 'here &rarr; ' + esc(B.toText(e))}: ${esc(B.fill(e.label, f.values))}</div>`;
      extra = (inc.length || anyIn.length ? '<div class="grp">entered when</div>' + anyIn.map(e => li(e, 'in')).join('') + inc.map(e => li(e, 'in')).join('') : '')
        + (out.length ? '<div class="grp">left when</div>' + out.map(e => li(e, 'out')).join('') : '');
    }
  }
  if (document.activeElement && document.activeElement.dataset && document.activeElement.dataset.p) return;
  if (!head) { $('thrEd').textContent = 'Click a state or a numbered arrow in any diagram: what the rover does there, when it enters / leaves it, and the thresholds behind it.'; return; }
  $('thrEd').innerHTML = `<div style="margin-bottom:6px">${head}</div>` + extra + (paths.length ? '<div class="grp">thresholds (live)</div>' + paths.map(p => { const d = f.nav.params[p]; if (!d) return '';
    const v = f.values[p]; if (d.unit === 'switch') return `<div class="tg"><span>${esc(d.label)} <small>${p}</small></span><div class="sw ${v ? 'on' : ''}" onclick="B.setParam('${p}',${!v})"></div></div>`;
    return `<div class="sl"><label><span>${esc(d.label)} <small>${p}</small></span><b>${v == null ? '-' : v} ${d.unit}</b></label><input type="range" data-p="${p}" min="${d.min}" max="${d.max}" step="${d.step}" value="${v ?? d.min}"
      oninput="this.previousElementSibling.querySelector('b').textContent=this.value+' ${d.unit}'" onchange="B.setParam('${p}',+this.value)"></div>`; }).join('') : '<div class="small">no thresholds behind this: it is a plain condition</div>');
  $('thrNote').textContent = B.changed.size ? 'Changed live (not saved yet): ' + [...B.changed].join(', ') : '';
};
B.setParam = async (path, value) => { const r = await post('/api/fsm', {action: 'param', path, value, persist: false}); if (r.ok) { B.changed.add(path); B.fsm.values[path] = r.value; B.renderThr(); B.renderNav(); } else alert(r.error || 'refused'); };
B.saveParams = async () => { const r = await post('/api/fsm', {action: 'save_params', paths: [...B.changed, 'search.recovery_order']}); $('thrNote').textContent = r.ok ? `saved ${r.saved} setting(s) to user_overrides.yaml` : 'save failed'; B.changed.clear(); };
B.revertParams = async () => { if (!confirm('Put the robot.yaml values back for the settings changed here (and the recovery order)?')) return;
  await post('/api/fsm', {action: 'revert_params', paths: [...new Set([...B.changed, ...Object.keys(B.fsm.values), 'search.recovery_order'])]}); B.changed.clear(); B.poll(); };
B.renderRec = () => {
  const f = B.fsm; if (!f) return; if (document.activeElement && document.activeElement.closest && document.activeElement.closest('#recEd')) return;
  const R = f.recovery, on = R.order, off = R.options.filter(o => !on.includes(o)), rows = on.map(o => [o, true]).concat(off.map(o => [o, false]));
  $('recEd').innerHTML = rows.map(([o, en], k) => `<div class="tg"><span><input type="checkbox" ${en ? 'checked' : ''} onchange="B.recToggle('${o}',this.checked)"> ${esc(R.labels[o] || o)} <small>${o}</small></span>
    <span>${en ? `<button onclick="B.recMove('${o}',-1)">&uarr;</button><button onclick="B.recMove('${o}',1)">&darr;</button>` : ''}</span></div>`).join('');
};
B.recPost = async order => { const r = await post('/api/fsm', {action: 'recovery_order', order, persist: false}); if (!r.ok) alert(r.error); B.changed.add('search.recovery_order'); B.poll(); };
B.recToggle = (o, on) => { const cur = B.fsm.recovery.order.slice(); if (on) cur.push(o); else { const i = cur.indexOf(o); if (cur.length < 2) { alert('At least one option must stay on'); B.renderRec(); return; } cur.splice(i, 1); } B.recPost(cur); };
B.recMove = (o, d) => { const cur = B.fsm.recovery.order.slice(), i = cur.indexOf(o), j = i + d; if (j < 0 || j >= cur.length) return; [cur[i], cur[j]] = [cur[j], cur[i]]; B.recPost(cur); };
B.renderStepEd = () => {
  const f = B.fsm; if (!f) return; if (document.activeElement && document.activeElement.closest && document.activeElement.closest('#stepEd') && document.activeElement.tagName === 'INPUT') return;
  const i = B.sel, st = B.plan[i];
  const errs = B.errs || [];
  $('planErr').innerHTML = errs.length ? errs.map(e => `${e.index >= 0 ? 'step ' + (e.index + 1) + ': ' : ''}${esc(e.msg)}`).join('<br>') : '';
  chip($('planState'), B.dirty ? 'edited, not applied' : (f.plan.custom ? 'custom plan' : 'generated plan'), B.dirty ? 'warn' : f.plan.custom ? 'acc' : '');
  if (!st) { $('stepEd').textContent = 'Click a step in the diagram.'; return; }
  const fields = f.mission.fields[st.kind] || [];
  let h = `<div class="row"><b>Step ${i + 1}</b><select onchange="B.setKind(this.value)">${f.mission.kinds.map(k => `<option ${k === st.kind ? 'selected' : ''}>${k}</option>`).join('')}</select>
    <button onclick="B.move(-1)">&uarr;</button><button onclick="B.move(1)">&darr;</button><button onclick="B.dup()">Duplicate</button><button class="stop" onclick="B.del()">Delete</button></div>`;
  fields.forEach(fd => { const v = st[fd.name], e = errs.find(x => x.index === i && x.field === fd.name);
    if (fd.type === 'bool') h += `<div class="tg"><span>${fd.name}</span><input type="checkbox" ${v === false ? '' : 'checked'} onchange="B.setField('${fd.name}',this.checked)"></div>`;
    else if (fd.type === 'target') h += `<div class="row"><label class="small" style="width:90px">${fd.name}</label><input type="text" size="12" list="tgts" value="${v ?? ''}" placeholder="tag id or p:name" onchange="B.setField('${fd.name}',this.value)"></div>`;
    else h += `<div class="row"><label class="small" style="width:90px">${fd.name}</label><input type="number" step="any" min="${fd.min}" max="${fd.max}" value="${v ?? ''}" placeholder="default" style="width:90px" onchange="B.setField('${fd.name}',this.value)"></div>`;
    if (e) h += `<div class="errtxt">${esc(e.msg)}</div>`; });
  h += `<datalist id="tgts">${(f.plan.markers || []).map(m => `<option value="${m}">`).join('')}${(f.plan.tasks || []).map(t => `<option value="p:${t}">`).join('')}${(f.plan.waypoints || []).map(t => `<option value="w:${t}">`).join('')}${(f.plan.routes || []).map(t => `<option value="r:${t}">`).join('')}</datalist>`;
  $('stepEd').innerHTML = h;
};
B.setField = (name, val) => B.edit(() => { const st = B.plan[B.sel]; if (val === '' || val == null) delete st[name]; else if (name === 'target') { const t = String(val).trim(); st[name] = t.startsWith('p:') ? t : (isNaN(+t) ? t : +t); } else if (typeof val === 'boolean') st[name] = val; else st[name] = +val; });
B.setKind = k => B.edit(() => { const st = B.plan[B.sel]; const keep = {kind: k}; if (st.target != null && k !== 'pause') keep.target = st.target; B.plan[B.sel] = keep; });
B.move = d => { const i = B.sel, j = i + d; if (j < 0 || j >= B.plan.length) return; B.edit(() => { [B.plan[i], B.plan[j]] = [B.plan[j], B.plan[i]]; B.sel = j; }); };
B.dup = () => B.edit(() => { B.plan.splice(B.sel + 1, 0, JSON.parse(JSON.stringify(B.plan[B.sel]))); B.sel++; });
B.del = () => B.edit(() => { B.plan.splice(B.sel, 1); B.sel = Math.min(B.sel, B.plan.length - 1); });
B.addStep = () => { const k = $('addKind').value, P = B.fsm.plan, tgt = k === 'goto_waypoint' ? 'w:' + ((P.waypoints || [])[0] || '') : k === 'follow_route' ? 'r:' + ((P.routes || [])[0] || '') : (P.markers || [0])[0]; B.edit(() => { const st = k === 'pause' ? {kind: 'pause', pause_s: 2} : {kind: k, target: tgt}; B.plan.splice(B.sel >= 0 ? B.sel + 1 : B.plan.length, 0, st); B.sel = B.sel >= 0 ? B.sel + 1 : B.plan.length - 1; }); };
B.send = async action => post('/api/fsm', {action, plan: B.plan});
B.validate = async () => { const r = await B.send('plan_validate'); B.errs = r.errors || []; if (r.ok) $('planErr').innerHTML = '<span style="color:var(--ok)">the plan is valid</span>'; else B.renderAll(); };
B.apply = async () => { const r = await B.send('plan_apply'); B.errs = r.errors || []; if (r.ok) { B.dirty = false; B.poll(); } B.renderAll(); };
B.savePlan = async () => { const r = await B.send('plan_save'); B.errs = r.errors || []; if (r.ok) { B.dirty = false; B.poll(); $('planErr').innerHTML = '<span style="color:var(--ok)">saved' + (r.applied ? ' and applied' : '; it applies when the mission is stopped') + '</span>'; } else B.renderAll(); };
B.revertPlan = async () => { if (!confirm('Delete the edited plan and go back to the plan generated from tour / roles / cycles (robot.yaml)?')) return; await post('/api/fsm', {action: 'plan_revert'}); B.dirty = false; B.undoS = []; B.redoS = []; B.errs = []; B.poll(); };
B.render = () => { if (!B.fsm) return; const ks = B.fsm.mission.kinds; if (ks.length && $('addKind').options.length !== ks.length) $('addKind').innerHTML = ks.map(k => `<option>${k}</option>`).join('');
  B.renderMission(); B.renderMStates(); B.renderNav(); B.renderSearch(); B.renderFlow(); B.renderTl(); B.renderThr(); B.renderRec(); B.renderStepEd(); };
B.renderAll = () => { B.render(); };
$('addKind').innerHTML = ['goto', 'excavate', 'dump', 'pause'].map(k => `<option>${k}</option>`).join('');
$('svgM').addEventListener('click', e => { const g = e.target.closest('.node[data-i]'); if (g) { B.sel = +g.dataset.i; B.renderMission(); B.renderStepEd(); } });
const pick = e => { const b = e.target.closest('[data-e]'), n = e.target.closest('[data-n]'), ms = e.target.closest('[data-m]');
  if (b) { B.selEdge = b.dataset.e; B.selNode = null; } else if (n) { B.selNode = n.dataset.n; B.selEdge = null; } else if (ms) { B.selNode = ms.dataset.m; B.selEdge = null; } else return; B.render(); };
['svgN', 'svgR', 'svgS', 'edgeList', 'flowBox', 'thrEd'].forEach(id => $(id).addEventListener('click', pick));
$('tlBox').addEventListener('click', e => { const d = e.target.closest('[data-seq]'); if (d) B.tlClick(+d.dataset.seq); });
$('tlReplay').onchange = e => { B.replay = e.target.checked; if (!B.replay) { B.queue = []; B.pumping = false; } };
