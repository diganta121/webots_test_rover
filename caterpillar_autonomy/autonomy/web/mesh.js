// Hand-written WebGL viewer for /api/mesh.ply (binary little-endian PLY written by autonomy/terrain/mesh.py). No external libraries.
(function () {
  "use strict";
  var cv = document.getElementById("c"), msg = document.getElementById("msg");
  var gl = cv.getContext("webgl");
  if (!gl) { msg.textContent = "WebGL is not available in this browser"; return; }
  var vs = "attribute vec3 p;attribute vec3 n;attribute vec3 c;uniform mat4 M;uniform mat4 V;varying vec3 vc;varying vec3 vn;" +
           "void main(){vc=c;vn=n;gl_Position=M*V*vec4(p,1.0);}";
  var fs = "precision mediump float;varying vec3 vc;varying vec3 vn;uniform vec3 L;" +
           "void main(){float d=max(dot(normalize(vn),normalize(L)),0.0);gl_FragColor=vec4(vc*(0.35+0.65*d),1.0);}";
  function sh(t, s) { var o = gl.createShader(t); gl.shaderSource(o, s); gl.compileShader(o);
    if (!gl.getShaderParameter(o, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(o)); return o; }
  var pr = gl.createProgram(); gl.attachShader(pr, sh(gl.VERTEX_SHADER, vs)); gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(pr); gl.useProgram(pr);
  var loc = { p: gl.getAttribLocation(pr, "p"), n: gl.getAttribLocation(pr, "n"), c: gl.getAttribLocation(pr, "c"),
              M: gl.getUniformLocation(pr, "M"), V: gl.getUniformLocation(pr, "V"), L: gl.getUniformLocation(pr, "L") };
  var bufV = gl.createBuffer(), bufI = gl.createBuffer(), bufW = gl.createBuffer(), nIdx = 0, nWire = 0, ext = gl.getExtension("OES_element_index_uint");
  var FOV = 0.9, basis = null, cam = { yaw: -Math.PI / 2, pitch: 0.95, dist: 10, tx: 0, ty: 0, tz: 0 }, home = null, mesh = null, info = {}, follow = false;

  function parsePly(buf) {
    var u8 = new Uint8Array(buf), s = "", i = 0;
    while (i < Math.min(u8.length, 2000)) { s += String.fromCharCode(u8[i++]); if (s.slice(-11) === "end_header\n") break; }
    if (s.slice(-11) !== "end_header\n") throw new Error("not a PLY");
    var nv = +/element vertex (\d+)/.exec(s)[1], nf = +/element face (\d+)/.exec(s)[1], dv = new DataView(buf), o = s.length;
    var vert = new Float32Array(nv * 9), idx = new Uint32Array(nf * 3);
    for (var k = 0; k < nv; k++, o += 27) {                       // x y z nx ny nz (float32) r g b (uint8)
      for (var j = 0; j < 6; j++) vert[k * 9 + j] = dv.getFloat32(o + 4 * j, true);
      for (j = 0; j < 3; j++) vert[k * 9 + 6 + j] = dv.getUint8(o + 24 + j) / 255;
    }
    for (k = 0; k < nf; k++, o += 13) for (j = 0; j < 3; j++) idx[k * 3 + j] = dv.getInt32(o + 1 + 4 * j, true);
    var nt = /comment note (.*)\n/.exec(s);
    return { vert: vert, idx: idx, nv: nv, nf: nf, note: nt ? JSON.parse(nt[1]) : "" };
  }
  function upload(m) {
    if (!ext && m.nv > 65535) throw new Error("mesh too large for this browser's WebGL (no 32-bit indices)");
    gl.bindBuffer(gl.ARRAY_BUFFER, bufV); gl.bufferData(gl.ARRAY_BUFFER, m.vert, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, bufI); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, m.idx, gl.STATIC_DRAW); nIdx = m.idx.length;
    var w = new Uint32Array(m.nf * 6);
    for (var k = 0; k < m.nf; k++) { var a = m.idx[3*k], b = m.idx[3*k+1], c = m.idx[3*k+2];
      w.set([a, b, b, c, c, a], k * 6); }
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, bufW); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, w, gl.STATIC_DRAW); nWire = w.length;
    var mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
    for (var i = 0; i < m.nv; i++) for (var d = 0; d < 3; d++) { var v = m.vert[i * 9 + d]; if (v < mn[d]) mn[d] = v; if (v > mx[d]) mx[d] = v; }
    cam.tx = (mn[0] + mx[0]) / 2; cam.ty = (mn[1] + mx[1]) / 2; cam.tz = (mn[2] + mx[2]) / 2;
    var ex = Math.max(mx[0] - mn[0], 1), ey = Math.max(mx[1] - mn[1], 1), asp = cv.clientWidth / Math.max(cv.clientHeight, 1);
    cam.dist = 1.2 * Math.max(ey / 0.9, ex / (0.9 * asp)) + 1.5;       // the whole floor fits width and height at the tilted view
    home = Object.assign({}, cam, { yaw: -Math.PI / 2, pitch: 0.95 });   // looking from the south edge (y = 0 side) towards the north
    mesh = m;
  }
  function mul(a, b) { var o = new Float32Array(16); for (var i = 0; i < 4; i++) for (var j = 0; j < 4; j++) { var s = 0;
    for (var k = 0; k < 4; k++) s += a[k * 4 + j] * b[i * 4 + k]; o[i * 4 + j] = s; } return o; }
  function proj(fov, asp, n, f) { var t = 1 / Math.tan(fov / 2); return new Float32Array([t / asp, 0, 0, 0, 0, t, 0, 0, 0, 0, (f + n) / (n - f), -1, 0, 0, 2 * f * n / (n - f), 0]); }
  function view() {                                                // z-up orbit camera
    var cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    var e = [cam.tx + cam.dist * cp * cy, cam.ty + cam.dist * cp * sy, cam.tz + cam.dist * sp], t = [cam.tx, cam.ty, cam.tz];
    var f = [t[0] - e[0], t[1] - e[1], t[2] - e[2]], l = Math.hypot(f[0], f[1], f[2]); f = f.map(function (x) { return x / l; });
    var s = [f[1] * 1 - f[2] * 0, f[2] * 0 - f[0] * 1, 0]; l = Math.hypot(s[0], s[1]) || 1; s = [s[0] / l, s[1] / l, 0];
    var u = [s[1] * f[2] - s[2] * f[1], s[2] * f[0] - s[0] * f[2], s[0] * f[1] - s[1] * f[0]];
    basis = { e: e, f: f, s: s, u: u };
    return new Float32Array([s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0,
      -(s[0]*e[0]+s[1]*e[1]+s[2]*e[2]), -(u[0]*e[0]+u[1]*e[1]+u[2]*e[2]), (f[0]*e[0]+f[1]*e[1]+f[2]*e[2]), 1]);
  }
  function draw() {
    var w = cv.clientWidth * devicePixelRatio, h = cv.clientHeight * devicePixelRatio;
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    gl.viewport(0, 0, w, h); gl.clearColor(0.08, 0.09, 0.11, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.enable(gl.DEPTH_TEST);
    if (!nIdx) return;
    gl.uniformMatrix4fv(loc.M, false, proj(FOV, w / h, cam.dist / 100, cam.dist * 20)); gl.uniformMatrix4fv(loc.V, false, view());
    gl.uniform3f(loc.L, -0.5, -0.6, 0.65);
    gl.bindBuffer(gl.ARRAY_BUFFER, bufV);
    gl.enableVertexAttribArray(loc.p); gl.vertexAttribPointer(loc.p, 3, gl.FLOAT, false, 36, 0);
    gl.enableVertexAttribArray(loc.n); gl.vertexAttribPointer(loc.n, 3, gl.FLOAT, false, 36, 12);
    gl.enableVertexAttribArray(loc.c); gl.vertexAttribPointer(loc.c, 3, gl.FLOAT, false, 36, 24);
    var wire = document.getElementById("wire").checked;
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wire ? bufW : bufI);
    gl.drawElements(wire ? gl.LINES : gl.TRIANGLES, wire ? nWire : nIdx, gl.UNSIGNED_INT, 0);
  }
  var shown = "", busy = false;
  var PAL = [["easy", 84, 160, 92], ["medium", 236, 200, 64], ["hard", 236, 124, 36], ["obstacle", 200, 40, 52], ["crater", 122, 74, 176],
             ["too steep", 150, 20, 110], ["not seen (filled)", 92, 98, 106], ["rover", 255, 0, 200], ["driven before (lane)", 0, 190, 175], ["fastest way", 255, 255, 255], ["optimal way", 60, 200, 255]];
  var ROUTE_NAME = { fastest: "fastest way", optimal: "optimal way" };
  function fmtRoute(r) { return r && (r.time_s || r.length_m) ? (r.time_s != null ? r.time_s.toFixed(0) + " s" : "no time") + (r.length_m != null ? ", " + r.length_m.toFixed(1) + " m" : "") : "not planned"; }
  function setLegend() {
    var el = document.getElementById("legend"), a = info.area_m2 || {}, r = info.routes || {}, h = "";
    PAL.forEach(function (c) {
      var extra = "";
      if (c[0] === "fastest way") extra = " <b>" + fmtRoute(r.fastest) + "</b>"; else if (c[0] === "optimal way") extra = " <b>" + fmtRoute(r.optimal) + "</b>";
      else if (c[0].indexOf("driven") === 0) extra = info.lanes_m != null ? " <b>" + info.lanes_m + " m</b>" : " <small>off</small>";
      else if (a[c[0].split(" (")[0]] != null) extra = " <small>" + a[c[0].split(" (")[0]] + " m\u00b2</small>";
      h += '<span class="it"><i style="background:rgb(' + c[1] + "," + c[2] + "," + c[3] + ')' + (c[0].indexOf("way") > 0 ? ";height:5px" : "") + '"></i>' + c[0] + extra + "</span>";
    });
    el.innerHTML = h + (info.route_driven ? ' <span class="it"><small>driven: ' + info.route_driven + "</small></span>" : "") +
      ' <span class="it"><small>black = never seen; the low red rim is the arena wall (drawn flat)</small></span>';
  }
  function followNow() {
    if (follow && info.rover) { cam.tx = info.rover.x; cam.ty = info.rover.y; cam.tz = 0; }
  }
  var stop = null, LOAD_S = 25;
  function load() {
    var kind = document.getElementById("kind").value, same = kind === shown;
    if (busy === kind) return;                                     // this one is on its way already
    if (stop) stop.abort();                                        // another layer was chosen: do not wait for the old one
    var ac = stop = new AbortController(), late = setTimeout(function () { ac.abort(); }, LOAD_S * 1000), note = "";
    busy = kind; if (!same) msg.textContent = "loading " + kind + " ...";
    document.getElementById("legend").style.display = kind === "terrain" ? "block" : "none";
    var st = kind === "terrain" ? fetch("/api/mesh/status?kind=terrain&wait=0", { signal: ac.signal }).then(function (r) { return r.json(); }).then(function (j) { info = j.info || {}; }).catch(function () {}) : Promise.resolve();
    fetch("/api/mesh.ply?kind=" + kind, { signal: ac.signal }).then(function (r) {
      if (!r.ok) return r.json().then(function (j) { var i = j.info || {}; throw new Error(kind + ": " + (i.why || i.error || j.error || j.state || r.status)); });
      return r.arrayBuffer();
    }).then(function (b) { return st.then(function () { return b; }); }).then(function (b) {
      if (stop !== ac) return;
      var m = parsePly(b), view0 = Object.assign({}, cam);
      if (m.nf) { upload(m); if (same) cam = view0; } else clear();
      shown = kind; msg.textContent = (m.nf ? m.nf + " triangles" : "nothing in this layer yet") + (m.note ? " - " + m.note : "");
      if (kind === "terrain") setLegend(); followNow(); draw();
    }).catch(function (e) {
      if (stop !== ac) return;                                     // replaced by a newer choice
      if (!same) { clear(); shown = ""; draw(); }                  // never show the old layer under the new name
      msg.textContent = (e.name === "AbortError" ? kind + ": no answer in " + LOAD_S + " s" : e instanceof TypeError ? "no connection to " + location.host + ": has the run ended, or is this another run's port?" : e.message) + " (trying again)";
    }).then(function () { clearTimeout(late); if (stop === ac) { stop = null; busy = false; } });
  }
  function clear() { nIdx = nWire = 0; mesh = null; ro.textContent = ""; }
  setInterval(function () { if (document.getElementById("live").checked && !document.hidden) load(); }, 3000);

  // hover readout: ray against the triangles on the CPU (a floor map has at most about 40 000 of them)
  var ro = document.getElementById("readout"), pend = null;
  function pick(px, py) {
    if (!mesh || !basis) return null;
    var w = cv.clientWidth, h = cv.clientHeight, th = Math.tan(FOV / 2), nx = (2 * px / w - 1) * th * (w / h), ny = (1 - 2 * py / h) * th;
    var e = basis.e, f = basis.f, s = basis.s, u = basis.u, d = [f[0] + s[0] * nx + u[0] * ny, f[1] + s[1] * nx + u[1] * ny, f[2] + s[2] * nx + u[2] * ny];
    var V = mesh.vert, I = mesh.idx, best = 1e18, bt = -1, bu = 0, bv = 0;
    for (var t = 0; t < I.length; t += 3) {
      var a = I[t] * 9, b = I[t + 1] * 9, c = I[t + 2] * 9;
      var e1x = V[b] - V[a], e1y = V[b + 1] - V[a + 1], e1z = V[b + 2] - V[a + 2], e2x = V[c] - V[a], e2y = V[c + 1] - V[a + 1], e2z = V[c + 2] - V[a + 2];
      var px_ = d[1] * e2z - d[2] * e2y, py_ = d[2] * e2x - d[0] * e2z, pz_ = d[0] * e2y - d[1] * e2x, det = e1x * px_ + e1y * py_ + e1z * pz_;
      if (Math.abs(det) < 1e-12) continue;
      var tx = e[0] - V[a], ty = e[1] - V[a + 1], tz = e[2] - V[a + 2], uu = (tx * px_ + ty * py_ + tz * pz_) / det;
      if (uu < 0 || uu > 1) continue;
      var qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x, vv = (d[0] * qx + d[1] * qy + d[2] * qz) / det;
      if (vv < 0 || uu + vv > 1) continue;
      var tt = (e2x * qx + e2y * qy + e2z * qz) / det;
      if (tt > 0 && tt < best) { best = tt; bt = t; bu = uu; bv = vv; }
    }
    if (bt < 0) return null;
    var ia = I[bt], ib = I[bt + 1], ic = I[bt + 2], k = (1 - bu - bv >= bu && 1 - bu - bv >= bv) ? ia : (bu >= bv ? ib : ic), zs = info.z_scale || 1;
    var A = ia * 9, B = ib * 9, C = ic * 9, ux = V[B] - V[A], uy = V[B + 1] - V[A + 1], uz = (V[B + 2] - V[A + 2]) / zs, wx = V[C] - V[A], wy = V[C + 1] - V[A + 1], wz = (V[C + 2] - V[A + 2]) / zs;
    var nX = uy * wz - uz * wy, nY = uz * wx - ux * wz, nZ = ux * wy - uy * wx, nl = Math.hypot(nX, nY, nZ) || 1;
    var col = [V[k * 9 + 6] * 255, V[k * 9 + 7] * 255, V[k * 9 + 8] * 255], name = "?", bd = 1e9;
    PAL.forEach(function (c) { var dd = Math.abs(c[1] - col[0]) + Math.abs(c[2] - col[1]) + Math.abs(c[3] - col[2]); if (dd < bd) { bd = dd; name = c[0]; } });
    return { x: e[0] + d[0] * best, y: e[1] + d[1] * best, z: (e[2] + d[2] * best) / zs, slope: Math.acos(Math.min(1, Math.abs(nZ) / nl)) * 180 / Math.PI, name: name };
  }
  function showPick(x, y) {
    var h = pick(x, y);
    ro.textContent = h ? h.name + "   height " + (h.z * 100).toFixed(1) + " cm   slope " + h.slope.toFixed(1) + "\u00b0   at x " + h.x.toFixed(2) + " y " + h.y.toFixed(2) + " m" : "";
  }
  function hover(ev) {
    if (drag || shown !== "terrain" || pend) return;
    var r = cv.getBoundingClientRect(), x = ev.clientX - r.left, y = ev.clientY - r.top;
    pend = requestAnimationFrame(function () { pend = null; showPick(x, y); });
  }
  var hp = /[?&]hover=(\d+),(\d+)/.exec(location.search);          // ?hover=px,py shows the readout for that pixel (permalink / test)
  if (/[?&]follow=1/.test(location.search)) setTimeout(function () { document.getElementById("follow").onclick(); }, 5000);   // ?follow=1 starts in follow mode
  if (hp) setTimeout(function () { showPick(+hp[1], +hp[2]); }, 6000);
  var drag = null;
  cv.addEventListener("pointerdown", function (e) { drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }; cv.setPointerCapture(e.pointerId); });
  cv.addEventListener("pointerup", function () { drag = null; });
  cv.addEventListener("pointermove", function (e) { if (!drag) { hover(e); return; } var dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) { var k = cam.dist * 0.002; follow = false; document.getElementById("follow").classList.remove("on");
      cam.tx += (-Math.sin(cam.yaw) * dx + Math.cos(cam.yaw) * dy * Math.sin(cam.pitch)) * k;
      cam.ty += (Math.cos(cam.yaw) * dx + Math.sin(cam.yaw) * dy * Math.sin(cam.pitch)) * k; }
    else { cam.yaw -= dx * 0.01; cam.pitch = Math.max(-1.5, Math.min(1.5, cam.pitch + dy * 0.01)); } draw(); });
  cv.addEventListener("wheel", function (e) { e.preventDefault(); cam.dist *= Math.exp(e.deltaY * 0.001); draw(); }, { passive: false });
  cv.addEventListener("contextmenu", function (e) { e.preventDefault(); });
  window.addEventListener("resize", draw);
  document.getElementById("top").onclick = function () { cam.pitch = 1.5; cam.yaw = -Math.PI / 2; draw(); };
  document.getElementById("fit").onclick = function () { if (home) { follow = false; document.getElementById("follow").classList.remove("on"); cam = Object.assign({}, home); draw(); } };
  document.getElementById("follow").onclick = function () {
    follow = !follow; this.classList.toggle("on", follow);
    if (follow) { cam.dist = Math.min(cam.dist, 5); cam.pitch = 0.7; followNow(); } else if (home) cam = Object.assign({}, home);
    draw();
  };
  document.getElementById("reload").onclick = load; document.getElementById("kind").onchange = load; document.getElementById("wire").onchange = draw;
  load();
})();
