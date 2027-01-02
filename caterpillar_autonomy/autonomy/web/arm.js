// Arm tab: draws what /api/arm computes (kinematics and jog checks are in Python, autonomy/arm/tool.py). No libraries.
const ARM = (() => {
  let D = null, q = null, pose = null, timer = null, ghost = null;
  const R = {x0: -0.2, x1: 1.5, z0: -0.3, z1: 1.2, y0: -0.8, y1: 0.8};
  const sideXY = (x, z, c) => [(x - R.x0) / (R.x1 - R.x0) * c.width, c.height - (z - R.z0) / (R.z1 - R.z0) * c.height];
  const topXY = (x, y, c) => [(x - R.x0) / (R.x1 - R.x0) * c.width, c.height / 2 - y / (R.y1 - R.y0) * c.height];
  function drawView(id, proj, ix, iy, groundLine) {
    const c = $(id), g = c.getContext('2d');
    g.clearRect(0, 0, c.width, c.height);
    if (groundLine) { g.strokeStyle = '#6b5'; g.beginPath(); let a = proj(R.x0, 0, c), b = proj(R.x1, 0, c); g.moveTo(...a); g.lineTo(...b); g.stroke(); }
    g.strokeStyle = '#789'; const rb = [proj(-0.75, 0, c), proj(0.75, 0, c)];       // rover body 1.5 m
    g.strokeRect(...proj(-0.75, groundLine ? 0.3 : 0.375, c), rb[1][0] - rb[0][0], groundLine ? 0.3 / (R.z1 - R.z0) * c.height : 0.75 / (R.y1 - R.y0) * c.height);
    const draw = (p, col, w) => { if (!p) return; g.strokeStyle = col; g.lineWidth = w; g.beginPath();
      p.points.forEach((v, i) => { const xy = proj(v[0], v[ix], c); i ? g.lineTo(...xy) : g.moveTo(...xy); }); g.stroke();
      g.fillStyle = col; p.points.forEach(v => { const xy = proj(v[0], v[ix], c); g.beginPath(); g.arc(xy[0], xy[1], 4, 0, 7); g.fill(); }); };
    draw(ghost, '#555', 2); draw(pose, '#4af', 4);
    if (D && D.actual && D.pose_actual) draw(D.pose_actual, '#fa4', 2);
    g.lineWidth = 1;
  }
  function draw() {
    drawView('armSide', (x, v, c) => sideXY(x, v, c), 2, 2, true);
    drawView('armTop', (x, v, c) => topXY(x, v, c), 1, 1, false);
  }
  async function refreshPose() {
    if (!q) return;
    const r = await post('/api/arm', {action: 'fk', servo: q});
    pose = r; $('armMsg').textContent = (r.violations && r.violations.length) ? 'LIMIT: ' + r.violations.join('; ') : `tip x ${r.tip[0].toFixed(3)} y ${r.tip[1].toFixed(3)} z ${r.tip[2].toFixed(3)} m, tool pitch ${r.pitch_deg.toFixed(1)} deg`;
    draw();
  }
  function buildJog() {
    $('armJog').innerHTML = D.order.map((n, i) => `<div class="row"><span style="width:80px">${n}</span><input type="range" min="${D.limits[i][0]}" max="${D.limits[i][1]}" step="0.5" value="${q[i]}" id="armQ${i}" style="flex:1" oninput="ARM.set(${i}, this.value)"><span id="armQv${i}" class="small" style="width:60px">${(+q[i]).toFixed(1)}</span></div>`).join('');
  }
  function buildCfg() {
    const f = (path, v, w = 6) => `<input size="${w}" value="${v}" onchange="ARM.param('${path}', this.value)">`;
    let h = `<div class="small">mount x ${f('arm.mount.x_m', D.mount.x_m)} y ${f('arm.mount.y_m', D.mount.y_m)} z ${f('arm.mount.z_m', D.mount.z_m)} yaw ${f('arm.mount.yaw_deg', D.mount.yaw_deg)}</div>`;
    D.order.forEach(n => { const j = D.joints[n], p = 'arm.joints.' + n + '.';
      h += `<div class="small" style="margin-top:6px"><b>${n}</b> axis ${j.axis} ch ${j.channel} link ${['x', 'y', 'z'].map((a, i) => a + ' ' + f(p + 'link', j.link[i], 5).replace("ARM.param('" + p + "link', this.value)", `ARM.link('${n}', ${i}, this.value)`)).join(' ')}<br>
        sign ${f(p + 'sign', j.sign, 3)} zero ${f(p + 'zero_deg', j.zero_deg, 5)} limits ${f(p + 'limit_lo_deg', j.limit_lo_deg, 5)} .. ${f(p + 'limit_hi_deg', j.limit_hi_deg, 5)} home ${f(p + 'home_deg', j.home_deg, 5)}<br>
        servo ${f(p + 'servo_min_deg', j.servo_min_deg, 4)}..${f(p + 'servo_max_deg', j.servo_max_deg, 4)} deg = ${f(p + 'us_min', j.us_min, 5)}..${f(p + 'us_max', j.us_max, 5)} us</div>`; });
    $('armCfg').innerHTML = h;
  }
  function drawCur() {
    const c = $('armCur'), g = c.getContext('2d'); g.clearRect(0, 0, c.width, c.height);
    if (D && D.current_fitted === false) {                       // the board sends zeros: they are not measurements
      g.fillStyle = '#fa4'; g.fillText('no current sensors: nothing is measured, NO overload or jam protection', 8, 20); return;
    }
    const H = (D && D.hist) || []; if (H.length < 2) return;
    const t0 = H[0][0], t1 = H[H.length - 1][0], mx = Math.max(500, ...H.map(r => Math.max(r[1], r[2], r[3], r[4])));
    [[1, '#4af'], [2, '#6c6'], [3, '#c66'], [4, '#ccc']].forEach(([k, col]) => { g.strokeStyle = col; g.beginPath();
      H.forEach((r, i) => { const x = (r[0] - t0) / Math.max(t1 - t0, 1e-3) * c.width, y = c.height - r[k] / mx * (c.height - 10) - 5; i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); });
    g.fillStyle = '#9ab'; g.fillText(mx.toFixed(0) + ' mA', 4, 12);
  }
  async function poll() {
    D = await getj('/api/arm');
    if (!D.ok) { $('armChip').textContent = D.error; return; }
    $('armChip').textContent = (D.enabled ? 'enabled' : 'DISABLED (arm.enabled)') + (D.hardware ? ' | hardware' : ' | simulator') + (D.board_state ? ' | board ' + D.board_state : '') + (D.current_fitted === false ? ' | no current sensors' : '') + (D.nack ? ' | NACK ' + D.nack : '') + (D.ovl ? ' | board OVL ' + D.ovl : '') + (D.block ? ' | STOPPED: ' + D.block : '');
    if (D.actual) { const r = await post('/api/arm', {action: 'fk', servo: D.actual.slice(0, D.order.length)}); D.pose_actual = r; }
    $('armTask').textContent = D.task ? JSON.stringify(D.task, null, 1) : 'no excavation task (arm.enabled and stage 6 start one)';
    drawCur(); draw();
  }
  return {
    async open() {
      D = await getj('/api/arm'); if (!D.ok) { $('armChip').textContent = D.error; return; }
      if (!q) q = D.home.slice(0, D.order.length);
      buildJog(); buildCfg(); await refreshPose();
      if (!timer) timer = setInterval(() => { if (TAB === 'arm') poll(); }, 400);
      $('armSide').onclick = e => { const c = $('armSide'), r = c.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * (R.x1 - R.x0) + R.x0, z = R.z1 - (e.clientY - r.top) / r.height * (R.z1 - R.z0); $('armTx').value = x.toFixed(3); $('armTz').value = z.toFixed(3); ARM.solve(); };
      $('armTop').onclick = e => { const c = $('armTop'), r = c.getBoundingClientRect(), x = (e.clientX - r.left) / r.width * (R.x1 - R.x0) + R.x0, y = (0.5 - (e.clientY - r.top) / r.height) * (R.y1 - R.y0); $('armTx').value = x.toFixed(3); $('armTy').value = y.toFixed(3); ARM.solve(); };
    },
    set(i, v) { q[i] = parseFloat(v); $('armQv' + i).textContent = (+v).toFixed(1); refreshPose(); },
    toHome() { q = D.home.slice(0, D.order.length); buildJog(); refreshPose(); },
    async solve() {
      const p = $('armTp').value.trim();
      const r = await post('/api/arm', {action: 'ik', target: [+$('armTx').value, +$('armTy').value, +$('armTz').value], pitch: p === '' ? null : +p, seed: q});
      if (!r.ok) { $('armMsg').textContent = 'IK: ' + r.reason; return; }
      q = r.servo_deg; buildJog(); pose = r.pose; $('armMsg').textContent = `IK ${r.method}: pitch ${r.pitch_deg.toFixed(1)} deg, error ${(r.error_m * 1000).toFixed(2)} mm`; draw();
    },
    async sendJog() { const r = await post('/api/arm', {action: 'jog', servo: q}); $('armMsg').textContent = r.ok ? 'sent' : 'not sent: ' + r.reason; },
    async operator(action) {
      if (action === 'confirm_home' && !confirm('Is the arm really at home, and is everybody clear of it?')) return;
      const r = await post('/api/arm', {action}); $('armMsg').textContent = r.ok ? 'accepted' : 'not accepted: ' + r.reason;
    },
    async param(path, v) { const r = await post('/api/param', {path, value: isNaN(+v) ? v : +v}); if (r.error) $('armMsg').textContent = r.error; D = await getj('/api/arm'); refreshPose(); },
    async link(name, i, v) { const l = D.joints[name].link.slice(); l[i] = +v; await ARM.param('arm.joints.' + name + '.link', l); },
  };
})();
window.ARM = ARM;
