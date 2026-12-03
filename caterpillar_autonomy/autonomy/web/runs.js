// Runs tab: the path a logged run actually drove (server side: autonomy/runlog.py, /api/runs, /api/run, /api/run.png).
const R = {
  names: null, run: null,
  async list() {
    const d = await (await fetch('/api/runs')).json();
    R.names = d.runs;
    $('runSel').innerHTML = d.runs.map(r => `<option value="${r.name}">${r.date || r.name} | stage ${r.stage} ${r.profile} | ${(r.bytes / 1e6).toFixed(1)} MB${r.name === d.current ? ' (this run)' : ''}</option>`).join('');
  },
  async load() {
    const n = $('runSel').value;
    if (!n) return;
    $('runSum').textContent = 'loading ...';
    $('runPng').href = '/api/run.png?name=' + encodeURIComponent(n);
    const d = await (await fetch('/api/run?name=' + encodeURIComponent(n))).json();
    if (d.error) { $('runSum').textContent = d.error; return; }
    R.run = d;
    $('runT').value = 1000;
    $('runSum').textContent = d.summary;
    $('runLeg').innerHTML = Object.entries(d.colors).filter(([k]) => d.rows.some(r => r.act === k))
      .map(([k, c]) => `<span style="display:inline-block;width:14px;height:4px;background:${c};margin:0 4px 2px 10px"></span>${k}`).join('');
    R.draw();
  },
  draw() {
    const d = R.run;
    if (!d || !d.rows.length) return;
    const cv = $('runCv'), g = cv.getContext('2d'), Wc = cv.width, Hc = cv.height, w = d.world, a = w.arena || {w: 9, h: 5, cx: 4.5, cy: 2.5};
    let x0 = a.cx - a.w / 2, x1 = a.cx + a.w / 2, y0 = a.cy - a.h / 2, y1 = a.cy + a.h / 2;
    d.rows.forEach(r => { x0 = Math.min(x0, r.x); x1 = Math.max(x1, r.x); y0 = Math.min(y0, r.y); y1 = Math.max(y1, r.y); });
    const pad = 0.3, s = Math.min(Wc / (x1 - x0 + 2 * pad), Hc / (y1 - y0 + 2 * pad));
    const P = (x, y) => [(x - x0 + pad) * s, Hc - (y - y0 + pad) * s];          // internal frame (y up) -> canvas (y down)
    g.clearRect(0, 0, Wc, Hc);
    g.strokeStyle = '#556'; g.lineWidth = 2;
    const A0 = P(a.cx - a.w / 2, a.cy + a.h / 2);
    g.strokeRect(A0[0], A0[1], a.w * s, a.h * s);
    const disc = (o, fill, line) => { const p = P(o.x, o.y); g.beginPath(); g.arc(p[0], p[1], o.r * s, 0, 7); g.fillStyle = fill; g.fill(); g.strokeStyle = line; g.lineWidth = 1; g.stroke(); };
    (w.rocks || []).forEach(o => disc(o, '#6d4c41', '#3e2723'));
    (w.craters || []).forEach(o => disc(o, 'rgba(255,183,77,.25)', '#ef6c00'));
    Object.entries(w.markers || {}).forEach(([k, m]) => {
      const p = P(m.x, m.y);
      g.fillStyle = '#fff'; g.fillRect(p[0] - 6, p[1] - 6, 12, 12);
      g.strokeStyle = '#fff'; g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(p[0] + 18 * Math.cos(m.normal_yaw), p[1] - 18 * Math.sin(m.normal_yaw)); g.stroke();
      g.fillStyle = '#ddd'; g.font = '12px sans-serif'; g.fillText('tag ' + k, p[0] + 8, p[1] - 8);
    });
    Object.entries(w.tasks || {}).forEach(([k, q]) => { const p = P(q.x, q.y); g.fillStyle = '#64b5f6'; g.font = '11px sans-serif'; g.fillText('x ' + k, p[0] - 4, p[1] + 4); });
    const tMax = d.rows[d.rows.length - 1].t, tCut = tMax * $('runT').value / 1000;
    const rows = d.rows.filter(r => r.t <= tCut);
    $('runTt').textContent = tCut.toFixed(1) + ' s';
    if ($('runPlan').checked) {
      const pl = d.plans.filter(p => p.t <= tCut).pop();
      if (pl) {
        g.setLineDash([6, 4]); g.strokeStyle = '#64b5f6'; g.lineWidth = 1.2; g.beginPath();
        pl.plan.forEach((q, i) => { const p = P(q[0], q[1]); i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]); });
        g.stroke(); g.setLineDash([]);
      }
    }
    if ($('runTruth').checked) {
      g.strokeStyle = 'rgba(255,255,255,.6)'; g.lineWidth = 1; g.beginPath();
      let st = false;
      rows.forEach(r => { if (!r.truth) return; const p = P(r.truth[0], r.truth[1]); st ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]); st = true; });
      g.stroke();
    }
    g.lineWidth = 3;
    for (let i = 1; i < rows.length; i++) {
      const p = rows[i - 1], q = rows[i];
      if (Math.hypot(q.x - p.x, q.y - p.y) > 1) continue;                          // a pose jump (re-init) is not driving
      g.strokeStyle = d.colors[p.act] || '#999'; g.beginPath();
      const A = P(p.x, p.y), B2 = P(q.x, q.y);
      g.moveTo(A[0], A[1]); g.lineTo(B2[0], B2[1]); g.stroke();
    }
    const r = rows.length ? rows[rows.length - 1] : d.rows[0], p = P(r.x, r.y);
    g.fillStyle = '#fff'; g.beginPath(); g.arc(p[0], p[1], 6, 0, 7); g.fill();
    g.strokeStyle = '#fff'; g.lineWidth = 2; g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(p[0] + 20 * Math.cos(r.yaw), p[1] - 20 * Math.sin(r.yaw)); g.stroke();
    if (r.goal) { const q = P(r.goal[0], r.goal[1]); g.strokeStyle = '#ffeb3b'; g.beginPath(); g.arc(q[0], q[1], 7, 0, 7); g.stroke(); }
    const esc = t => String(t).replace(/[&<>]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;'}[c]));
    const ev = d.events.filter(e => e.t <= tCut).slice(-3).map(e => `${e.t.toFixed(1)} s [${e.cat}] ${esc(e.msg)}`).join('<br>');
    $('runNow').innerHTML = `<b>time</b><span>${r.t.toFixed(1)} s</span><b>mission</b><span>${r.mission}</span><b>doing</b><span>${r.node} (${r.act})</span>
      <b>target</b><span>${r.target}</span><b>pose</b><span>${r.x.toFixed(2)}, ${r.y.toFixed(2)}, ${(r.yaw * 57.3).toFixed(0)} deg</span>
      <b>command</b><span>v ${(+r.v).toFixed(2)} w ${(+r.w).toFixed(2)}</span><b>said</b><span>${esc(r.narrative || '-')}</span><b>last events</b><span>${ev || '-'}</span>`;
  },
};

// Record button (header): App.record() via /api/cmd {name: 'record'}
let REC_ON = false;
function toggleRec() { cmd('record', {on: !REC_ON}); }
function recChip(s) {
  const r = s.record, b = $('recBtn');
  REC_ON = !!(r && r.active);
  b.style.background = REC_ON ? '#7f1d1d' : '';
  b.innerHTML = REC_ON ? `&#9632; Stop rec ${r.secs.toFixed(0)} s, ${r.mb} MB${r.dropped ? ', ' + r.dropped + ' dropped' : ''}` : '&#9679; Rec';
  b.title = REC_ON ? 'Recording to ' + r.path : 'Record every control tick (camera + sensors + commands) for replay: main_replay.py / tools/replay.py';
}
