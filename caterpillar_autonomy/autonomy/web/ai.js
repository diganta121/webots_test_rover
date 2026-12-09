// AI tab: what the vision-language model was asked, what it answered, what the navigator did with it (GET /api/ai), and the
// settings: backend, server address, model, timeout, on/off, Test connection (POST /api/ai). Plain page code, no libraries.
// The page only draws; the checks (URL, model, timeout) and the live apply are in Python (autonomy/ai/control.py, App.ai_action).
const AI = (() => {
  let timer = null, last = null, formReady = false, refreshing = false;
  const STATE_COL = {used: '#7c7', ignored: '#fa4', error: '#f66', stale: '#999', recorded: '#aaa'};
  const KIND_TEXT = {
    ollama: 'Ollama on a computer (this one or the LAN)',
    remote: 'VLM hint server (tools/vlm_server.py on another computer)',
    ground_station: 'ground station hosts the model',
    mock: 'mock (canned answers, no model)'
  };

  function open() {
    if (!timer) timer = setInterval(() => { if (TAB === 'ai') refresh(); }, 1500);
    refresh();
  }

  async function refresh() {
    if (refreshing) return;
    refreshing = true;
    try {
      last = await getj('/api/ai');
      if (!formReady) fillForm();
      renderStatus();
    } catch (e) {
      $('aiChip').textContent = 'cannot reach the dashboard: ' + e;
    } finally {
      refreshing = false;
    }
  }

  // the settings form is filled once (and after an apply / a change of backend), so typing is not overwritten by the 1.5 s refresh
  function fillForm() {
    if (!last) return;
    $('aiKind').innerHTML = last.kinds.map(k => `<option value="${k}">${esc(KIND_TEXT[k] || k)}</option>`).join('');
    $('aiKind').value = last.kind;
    $('aiEnabled').checked = !!last.enabled;
    formReady = true;
    fillFields();
  }

  // the address, model and timeout shown are the ones of the chosen backend
  function fillFields() {
    const k = $('aiKind').value;
    const stored = k === 'remote' ? last.remote : last.ollama;
    $('aiUrl').value = k === 'remote' || k === 'ollama' ? (stored.url || '') : '';
    $('aiUrl').disabled = !(k === 'remote' || k === 'ollama');
    $('aiTimeout').value = k === 'remote' || k === 'ollama' ? (stored.timeout_s ?? '') : '';
    $('aiTimeout').disabled = !(k === 'remote' || k === 'ollama');
    $('aiModel').value = k === 'ollama' ? (last.model || '') : '';
    $('aiModel').disabled = k !== 'ollama';
    $('aiModel').placeholder = k === 'remote' ? "the server's model: set on that computer" : 'e.g. qwen2.5vl:3b';
    $('aiHelp').textContent = {
      ollama: 'Address of the Ollama server (http://IP:11434 on the other computer, Ollama listening on the LAN). The model must be downloaded there.',
      remote: 'Address of tools/vlm_server.py (http://IP:8771). The token is the environment variable CATERPILLAR_TOKEN (same value on both computers), never typed here.',
      ground_station: 'The model runs in ground_station.py; hints come back over the telemetry link. Nothing to set here.',
      mock: 'Canned answers for tests. No computer is contacted.'
    }[k] || '';
  }

  function formValues() {
    return {kind: $('aiKind').value, url: $('aiUrl').value.trim(), model: $('aiModel').value.trim(),
            timeout_s: $('aiTimeout').value === '' ? null : Number($('aiTimeout').value), enabled: $('aiEnabled').checked};
  }

  function say(text, good) {
    $('aiMsg').textContent = text;
    $('aiMsg').style.color = good === false ? '#f66' : good ? '#7c7' : '';
  }

  async function apply() {
    say('applying ...');
    const r = await post('/api/ai', Object.assign({action: 'set'}, formValues()));
    if (!r.ok) { say('Not applied: ' + (r.error || 'the dashboard did not answer'), false); return; }
    say('Applied live: ' + Object.keys(r.settings).join(', ') + '. The core keeps running; the advisor was rebuilt.', true);
    last = r.state;
    formReady = false;
    fillForm();
    renderStatus();
  }

  async function test() {
    say('asking the server ...');
    const r = await post('/api/ai', Object.assign({action: 'test'}, formValues()));
    if (!r.ok) { say('Test not run: ' + (r.error || 'the dashboard did not answer'), false); return; }
    const t = r.test;
    const head = t.ok === true ? 'OK' : t.ok === false ? 'FAILED' : 'nothing to test';
    const models = t.models && t.models.length ? ' Models there: ' + t.models.slice(0, 8).join(', ') + '.' : '';
    say(`${head} (${t.latency_ms} ms): ${t.detail}.${models}`, t.ok === true ? true : t.ok === false ? false : undefined);
  }

  function renderStatus() {
    const s = last;
    const adv = s.advisor;
    const chip = !s.camera ? ['off', ''] : !s.enabled ? ['AI off', ''] : !adv ? ['on, not running', 'warn'] :
      adv.hosted ? ['ground station', 'acc'] : adv.online ? ['online', 'ok'] : ['offline', 'bad'];
    $('aiChip').innerHTML = `<span class="chip ${chip[1]}">${esc(chip[0])}</span>`;
    $('aiNote').textContent = s.note || (adv ? 'Running: ' + adv.backend + (adv.online ? '' : ' (' + (adv.off_reason || 'no answer') + ')') : '');
    $('aiLocal').textContent = s.dashboard_local_only
      ? 'This dashboard only listens on 127.0.0.1 (dashboard.host): other computers cannot open this page. The AI settings still apply to the rover.'
      : '';
    $('aiCounters').innerHTML = adv ? counters(adv) : '<div class="small">no questions yet</div>';
    const h = s.history || [];
    $('aiHist').innerHTML = h.length ? histTable(h) : '<div class="small">' + (s.enabled ? 'no questions asked yet (the marker question runs while the navigator searches for a tag)' : 'AI is off: no questions are asked') + '</div>';
  }

  function counters(a) {
    const ign = Object.entries(a.ignored || {});
    const ignTxt = ign.length ? ign.map(([k, v]) => `${esc(k)} ${v}`).join(', ') : 'none';
    const ms = a.ms_p50 == null ? '-' : `${a.ms_p50} / ${a.ms_p90} ms`;
    return `<table class="tbl"><tr><th>asked</th><th>answered</th><th>failed</th><th>used by the navigator</th><th>ignored (by reason)</th><th>too old</th><th>latency p50 / p90</th></tr>
      <tr><td>${a.calls}</td><td>${a.calls - a.fails}</td><td class="${a.fails ? 'bad' : ''}">${a.fails}</td><td class="ok">${a.used}</td><td>${ignTxt}</td><td>${a.stale}</td><td>${ms}</td></tr></table>`;
  }

  function histTable(h) {
    return '<table class="tbl"><tr><th>rover t (s)</th><th>question</th><th>sent</th><th>answer</th><th>what happened</th><th>ms</th><th>backend</th></tr>' +
      h.map(r => {
        const img = r.has_thumb ? `<a href="/api/ai/image?id=${r.id}" target="_blank"><img src="/api/ai/image?id=${r.id}" width="160" loading="lazy" style="border-radius:4px"></a>` : '-';
        const parsed = Object.entries(r.parsed || {}).filter(([k, v]) => v != null && k !== 'box_frac' && k !== 'xfrac').map(([k, v]) => `${k}=${typeof v === 'object' ? JSON.stringify(v) : v}`).join(' ');
        const col = STATE_COL[r.state] || '#aaa';
        return `<tr><td>${r.t}</td><td>${esc(r.task)}<details><summary class="small">prompt</summary><pre class="small" style="white-space:pre-wrap">${esc(r.prompt)}</pre></details></td>
          <td>${img}</td>
          <td style="max-width:260px"><div class="small">${esc(parsed)}</div>${r.error ? '<div class="bad">' + esc(r.error) + '</div>' : ''}
            <details><summary class="small">raw answer</summary><pre class="small" style="white-space:pre-wrap">${esc(r.raw) || '(none)'}</pre></details></td>
          <td><span style="color:${col}">${esc(r.state)}</span><div class="small">${esc(r.outcome)}</div></td>
          <td>${r.ms}</td><td class="small" title="${esc(r.model)}">${esc(r.backend)}</td></tr>`;
      }).join('') + '</table>';
  }

  return {open, apply, test, refresh, fillFields, formValues};
})();
window.AI = AI;   // a top-level `const` is not a property of window: app.js and other pages look for window.AI
