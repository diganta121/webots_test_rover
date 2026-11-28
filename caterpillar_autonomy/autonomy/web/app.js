// Caterpillar rover dashboard. Plain JavaScript, no libraries. Served by autonomy/dashboard.py.
const $ = id => document.getElementById(id);
let S = {}, W = null, dragging = null, built = false, TAB = 'dash';
const post = (u, b) => fetch(u, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(b || {})}).then(r => r.json()).catch(() => ({}));
const getj = u => fetch(u).then(r => r.json());
const cmd = (name, arg) => post('/api/cmd', {name, arg});
const world = a => post('/api/cmd', {name: 'world', arg: a});
const conn = (kind, spec) => post('/api/cmd', {name: 'connect', arg: {kind, spec}});
const stPost = (action, step, value) => post('/api/selftest', {action, step, value});
const fmt = (v, d = 2) => v == null ? '-' : (typeof v === 'number' ? v.toFixed(d) : v);
const kvRows = rows => rows.map(r => `<b>${r[0]}</b><span>${r[1]}</span>`).join('');
const setParamText = (path, value) => post('/api/param', {path, value});
function chip(el, txt, cls) { el.textContent = txt; el.className = 'chip ' + (cls || ''); }
function openST() { $('st').classList.add('open'); }
function closeST() { $('st').classList.remove('open'); }
function setTour() { cmd('set_tour', $('tour').value); }
function addTask() { const n = $('newTask').value.trim(); if (n && W) world({op: 'set_task', name: n, x: W.W / 2, y: W.H / 2, heading_deg: 0}); }
$('mode').onchange = e => cmd('set_mode', e.target.value);
$('stage').onchange = e => cmd('set_stage', parseInt(e.target.value));

// ---------------------------------------------------------------- tabs
const TABS = [['dash', 'Dashboard'], ['setup', 'Setup'], ['sens', 'Sensors & graphs'], ['vis', 'Vision / SLAM'], ['tools', 'Tools'], ['conn', 'Connections'], ['log', 'Log']];
$('tabs').innerHTML = TABS.map(t => `<button data-t="${t[0]}" class="${t[0] == 'dash' ? 'on' : ''}">${t[1]}</button>`).join('');
function showTab(t) {
  TAB = t;
  document.querySelectorAll('.tab').forEach(x => x.classList.toggle('on', x.id === 'tab-' + t));
  document.querySelectorAll('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.t === t));
  if (t === 'conn') loadPorts();
  if (t === 'vis') $('vid2').src = '/video';
  if (t === 'sens') loadSigNames();
  if (t === 'log') renderLog();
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
const LAY = {grid: true, scan: true, trail: true, slam: false, crumbs: false, learned: true, sigma: true, seen: false, tags: true};
document.querySelectorAll('[data-layer]').forEach(c => c.onchange = () => { LAY[c.dataset.layer] = c.checked; });
const ED = {tool: 'select', sel: null, drag: null, moved: false};
const TOOLS = [['select', 'Select / drag'], ['rock', '+ Rock'], ['crater', '+ Crater'], ['marker', '+ Tag'], ['delete', 'Delete']];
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
  {const bm = W.berm; const [x0, y0] = px(bm.x - bm.w / 2, bm.y - bm.h / 2); c.strokeStyle = '#e57373'; c.strokeRect(x0, y0, bm.w * sc, bm.h * sc); c.fillStyle = '#e57373'; c.fillText('berm', x0 + 3, y0 + 12);}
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
  {const s = W.start; const [x, y] = px(s.x, s.y); if (LAY.sigma) { c.beginPath(); c.arc(x, y, Math.max(3, s.sigma_m * sc), 0, 7); c.strokeStyle = '#66bb6a88'; c.stroke(); }
    arrow(s.x, s.y, s.heading_deg, 0.45, '#66bb6a', 3); c.beginPath(); c.arc(x, y, 7, 0, 7); c.fillStyle = '#66bb6a'; c.fill(); c.fillStyle = '#fff'; c.fillText('start', x + 9, y - 6);
    if (ED.sel && ED.sel[0] == 'start') { c.strokeStyle = '#4da3ff'; c.strokeRect(x - 10, y - 10, 20, 20); } }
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
  if (ED.tool === 'delete' && h) { if (h[0] === 'obs') world({op: 'del_obstacle', uid: h[1]}); else if (h[0] === 'marker') world({op: 'del_marker', id: +h[1]}); return; }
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
  ED.moved = true; drawMap(msc);
});
window.addEventListener('mouseup', () => {
  if (!ED.drag || !ED.moved) { ED.drag = null; return; }
  const [t, id] = ED.drag; ED.drag = null; ED.moved = false;
  if (t === 'marker') { const m = W.markers[id]; world({op: 'set_marker', id: +id, x: m.x, y: m.y, facing_deg: m.facing_deg}); }
  else if (t === 'start') { const s = W.start; world({op: 'set_start', x: s.x, y: s.y, heading_deg: s.heading_deg}); }
  else if (t === 'task') { const k = W.tasks[id]; world({op: 'set_task', name: id, x: k.x, y: k.y, heading_deg: k.heading_deg}); }
  else if (t === 'obs') { const o = W.obstacles.find(o => o.uid == id); world({op: 'move_obstacle', uid: id, x: o.x, y: o.y}); }
  setTimeout(showSel, 200);
});
document.addEventListener('keydown', e => {
  if (e.key === 'Delete' && ED.sel && TAB === 'setup' && document.activeElement.tagName !== 'INPUT') {
    if (ED.sel[0] === 'obs') world({op: 'del_obstacle', uid: ED.sel[1]}); else if (ED.sel[0] === 'marker') world({op: 'del_marker', id: +ED.sel[1]}); ED.sel = null; }
});
function showSel() {
  if (!W || !ED.sel) { $('selBox').innerHTML = 'Click an item on the map. Drag the square/dot to move it and the arrow tip to rotate it.'; return; }
  const [t, id] = ED.sel; let h = '';
  const inp = (k, v, st) => `<label class="small">${k}</label><input id="f_${k}" type="number" step="${st || 0.01}" value="${(+v).toFixed(3)}" style="width:86px">`;
  if (t === 'marker') { const m = W.markers[id]; if (!m) return; h = `<b>Tag ${id}</b><div class="row">${inp('x', m.x)}${inp('y', m.y)}${inp('facing', m.facing_deg, 1)}</div><div class="row">${inp('sigma', m.sigma_m)}${inp('z', m.center_z)}${inp('size', m.size_m)}</div>
    <div class="small">x, y in metres from the top-left corner (y down). facing = where the tag points (0 = right, 90 = down). sigma = how far the real tag may be from here.</div><button class="acc" onclick="selApply()">Apply</button> <button onclick="world({op:'del_marker',id:${id}})">Delete</button>`; }
  else if (t === 'start') { const s = W.start; h = `<b>Start pose</b><div class="row">${inp('x', s.x)}${inp('y', s.y)}${inp('facing', s.heading_deg, 1)}</div><div class="row">${inp('sigma', s.sigma_m)}${inp('sigdeg', s.sigma_deg, 1)}</div><div class="small">The pose filter starts here with this uncertainty (m / deg).</div><button class="acc" onclick="selApply()">Apply</button>`; }
  else if (t === 'task') { const k = W.tasks[id]; if (!k) return; h = `<b>Task point ${id}</b><div class="row">${inp('x', k.x)}${inp('y', k.y)}${inp('facing', k.heading_deg, 1)}</div><div class="small">Use as p:${id} in the tour or roles.</div><button class="acc" onclick="selApply()">Apply</button>`; }
  else if (t === 'obs') { const o = W.obstacles.find(o => o.uid == id); if (!o) return; h = `<b>${o.kind} #${id}</b><div class="row">${inp('x', o.x)}${inp('y', o.y)}${inp('r', o.r)}</div><button class="acc" onclick="selApply()">Apply</button> <button onclick="world({op:'del_obstacle',uid:${id}})">Delete</button>`; }
  $('selBox').innerHTML = h;
}
function selApply() {
  const [t, id] = ED.sel, v = k => +$('f_' + k).value;
  if (t === 'marker') world({op: 'set_marker', id: +id, x: v('x'), y: v('y'), facing_deg: v('facing'), sigma_m: v('sigma'), center_z: v('z'), size_m: v('size')});
  else if (t === 'start') world({op: 'set_start', x: v('x'), y: v('y'), heading_deg: v('facing'), sigma_m: v('sigma'), sigma_deg: v('sigdeg')});
  else if (t === 'task') world({op: 'set_task', name: id, x: v('x'), y: v('y'), heading_deg: v('facing')});
  else if (t === 'obs') world({op: 'move_obstacle', uid: id, x: v('x'), y: v('y'), r: v('r')});
}
$('flipH').onclick = () => world({op: 'flip', h: !(S.flips && S.flips.h), v: !!(S.flips && S.flips.v)});
$('flipV').onclick = () => world({op: 'flip', h: !!(S.flips && S.flips.h), v: !(S.flips && S.flips.v)});
async function worldLoop() {
  if (TAB === 'setup' || TAB === 'dash' || TAB === 'vis') {
    if (!ED.drag) { try { W = await getj('/api/world'); } catch (e) {} }
    if (TAB === 'dash') drawMap($('mapDash'));
    else if (TAB === 'setup') { drawMap($('mapSetup')); const a = document.activeElement; if (!ED.drag && !(a && (a.id || '').startsWith('f_'))) showSel(); }
  }
  setTimeout(worldLoop, TAB === 'setup' ? 300 : 600);
}
worldLoop();

// ================================================================ STATUS / DASHBOARD
function render(s) {
  buildOnce(s);
  const m = s.mission || '-';
  chip($('cMission'), 'Mission: ' + m + (s.target != null ? '  ' + (typeof s.target == 'string' ? s.target : 'tag ' + s.target) : ''), m === 'FAULT' ? 'bad' : m === 'GOTO' ? 'acc' : m === 'DONE' ? 'ok' : '');
  chip($('cNav'), 'Nav: ' + (s.nav || '-'));
  chip($('cLink'), s.link ? 'motor link ok' : 'motor link DOWN', s.link ? 'ok' : 'bad');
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
    ['IMU', s.imu ? (im.ok ? `yaw ${fmt((im.world ?? im.raw) * 57.3, 0)}  roll ${im.roll}  pitch ${im.pitch}  speed scale ${im.scale}` + (im.slip ? '  SLIP' : '') + (im.stalled ? '  STALLED' : '') + (im.tilt ? '  TILT' : '') : 'no data') : 'off'],
    ['Odometry from', s.odo + (s.enc ? `  (encoders ${s.enc.state})` : '')],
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
  $('flipH').classList.toggle('on', !!(s.flips && s.flips.h)); $('flipV').classList.toggle('on', !!(s.flips && s.flips.v));
  if (TAB === 'sens') renderSens(s); if (TAB === 'vis') renderVis(s); if (TAB === 'tools') renderTools(s); if (TAB === 'conn') renderConn(s);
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
let depthT = 0;
function renderVis(s) {
  if (s.depth && Date.now() - depthT > 400) { depthT = Date.now(); $('depthImg').src = '/depth.jpg?' + depthT; }
  const d = s.depth; $('depthKv').innerHTML = d ? kvRows([['Nearest', fmt(d.min_range) + ' m'], ['Valid pixels', Math.round(d.valid * 100) + '%'], ['Obstacle bins', d.obstacles], ['Crater cells', d.craters], ['Floor residual', fmt(d.floor, 3) + ' m (0 = calibrated)']]) : '<span class="small">depth camera off (Sensors on / off)</span>';
  const y = s.yolo; $('yoloKv').innerHTML = y ? kvRows([['Backend', y.backend], ['Rate', `${y.fps} /s (${y.ms} ms)`], ['Detections now', y.n], ['Learned landmarks', y.landmarks], ['Error', y.error || '-']]) : '<span class="small">YOLO off (Sensors on / off)</span>';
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
    drawPat(r); $('patLegend').innerHTML = Object.keys(src).map(k => `<span><i style="background:${SRC_COL[k]}"></i>${k}</span>`).join(''); }
  const t = s.tuner;
  $('tunePrompt').innerHTML = t.prompt ? `<div class="prompt"><div style="margin-bottom:8px">${t.prompt.text}</div>${t.prompt.options.map(o => `<button class="acc" onclick="post('/api/tune',{action:'answer',value:'${o}'})">${o}</button>`).join(' ')}</div>` : '';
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
async function loadPorts() {
  try { const r = await getj('/api/ports'); $('connNote').style.display = r.hardware ? 'none' : ''; $('connNote').textContent = r.hardware ? '' : 'This is the simulator / Webots: there are no serial devices to connect. These controls work when you run main_real.py.';
    const opts = '<option value="auto">auto</option>' + r.serial.map(p => `<option>${p}</option>`).join('');
    ['motorPort', 'sensorPort', 'mechPort'].forEach(id => { $(id).innerHTML = opts; });
    $('portList').textContent = 'serial ports: ' + (r.serial.join(', ') || 'none found (is pyserial installed? is the board plugged in?)');
    const hc = S.hw_cfg || {};
    const pick = (id, v) => { if (v && [...$(id).options].some(o => o.value == v)) $(id).value = v; };
    pick('motorPort', hc.motor_port); pick('mechPort', hc.mechanism_port);
    if (hc.lidar_port && String(hc.lidar_port).startsWith('tcp')) $('sensorTcp').value = hc.lidar_port; else pick('sensorPort', hc.lidar_port);
    $('camIndex').innerHTML = [0, 1, 2, 3, 4, 5].map(i => `<option>${i}</option>`).join(''); if (hc.camera_index != null) $('camIndex').value = hc.camera_index;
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
  chip($('cMech'), me.connected ? 'connected ' + (me.port || '') : 'not connected', me.connected ? 'ok' : '');
  $('motorKv').innerHTML = m.connected ? kvRows([['CH5', m.ch5 ?? '-'], ['RC valid', m.rc_valid], ['Manual', m.manual], ['Sent PWM L / R', (m.sent_pwm || []).join(' / ')], ['ACKs / errors', `${m.acks} / ${m.errs}`]]) : '';
  const is = l.imustat || {};
  $('sensorKv').innerHTML = kvRows([['Scans', `${fmt(l.scan_hz, 1)} /s, ${l.pts_last || 0} points`], ['Link load', l.link_load != null ? Math.round(l.link_load * 100) + '% of ' + l.link_capacity_bps + ' B/s' : (l.bytes_per_s ? l.bytes_per_s + ' B/s' : '-')],
    ['Handshake', l.hello ? 'HELLO_ACK ESP32_SENSOR' : 'none (original LiDAR-only sketch?)'], ['IMU', l.imu_present ? `present, ${fmt(l.imu_hz, 0)} Hz` : 'absent: LiDAR-only fallback'],
    ['BNO055', is.mode ? `${is.mode} cal ${is.sys}/${is.gyro}/${is.accel}/${is.mag}, offsets saved: ${is.saved ? 'yes' : 'no'}, ${is.temp} °C` : '-'], ['Replies', (l.replies || []).join(' ') || '-']]);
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

// ================================================================ SELF TEST
function renderST(t) {
  if (!t) return;
  $('steps').innerHTML = t.steps.map(x => `<div class="step"><span class="badge ${x.status}">${x.status}</span>
    <div><div class="t">${x.title}</div><div class="d">${x.desc}</div><div class="m">${x.msg || ''}</div></div>
    <div class="row"><button onclick="stPost('run','${x.id}')" ${t.busy ? 'disabled' : ''}>Run</button><button onclick="stPost('skip','${x.id}')">Skip</button>${x.feature ? `<button onclick="stPost('disable','${x.id}')">Disable ${x.feature}</button>` : ''}</div></div>`).join('');
  const pr = t.prompt;
  if (pr) { if ($('prompt').dataset.k !== pr.text) { $('prompt').dataset.k = pr.text;
      $('prompt').innerHTML = `<div class="prompt"><div style="margin-bottom:8px">${pr.text}</div>${pr.number ? '<input id="pnum" type="number" step="0.01" placeholder="value"> ' : ''}${pr.options.map((o, i) => `<button class="acc" onclick="answer(${i})">${o}</button>`).join(' ')}</div>`;
      window._opts = pr.options; openST(); } }
  else { $('prompt').innerHTML = ''; $('prompt').dataset.k = ''; }
  const fx = Object.entries(t.fixes || {}); $('fixes').textContent = fx.length ? 'Pending fixes: ' + fx.map(([k, v]) => k + ' = ' + JSON.stringify(v)).join(',  ') : 'No pending fixes'; $('saveBtn').disabled = !fx.length;
}
function answer(i) { const n = $('pnum'); const o = window._opts[i]; stPost('answer', null, (o === 'Submit' && n && n.value) ? n.value : o); }

async function tick() { try { const r = await fetch('/api/state'); S = await r.json(); render(S); } catch (e) { chip($('cLink'), 'dashboard offline', 'bad'); } setTimeout(tick, 300); }
tick();
{ const h = (location.hash || '').slice(1); if (h === 'selftest') openST(); else if (TABS.some(t => t[0] === h)) showTab(h); }
setInterval(() => { if (TAB === 'dash') $('lid').src = '/lidar.png?' + Date.now(); }, 500);
