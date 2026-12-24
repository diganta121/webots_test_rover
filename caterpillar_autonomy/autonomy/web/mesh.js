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
  var cam = { yaw: 0.8, pitch: 0.7, dist: 10, tx: 0, ty: 0, tz: 0 }, home = null;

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
    return { vert: vert, idx: idx, nv: nv, nf: nf };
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
    cam.dist = 1.2 * Math.max(mx[0] - mn[0], mx[1] - mn[1], 1);
    home = Object.assign({}, cam, { yaw: 0.8, pitch: 0.7 });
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
    return new Float32Array([s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0,
      -(s[0]*e[0]+s[1]*e[1]+s[2]*e[2]), -(u[0]*e[0]+u[1]*e[1]+u[2]*e[2]), (f[0]*e[0]+f[1]*e[1]+f[2]*e[2]), 1]);
  }
  function draw() {
    var w = cv.clientWidth * devicePixelRatio, h = cv.clientHeight * devicePixelRatio;
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    gl.viewport(0, 0, w, h); gl.clearColor(0.08, 0.09, 0.11, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.enable(gl.DEPTH_TEST);
    if (!nIdx) return;
    gl.uniformMatrix4fv(loc.M, false, proj(0.9, w / h, cam.dist / 100, cam.dist * 20)); gl.uniformMatrix4fv(loc.V, false, view());
    gl.uniform3f(loc.L, 0.4, -0.3, 1.0);
    gl.bindBuffer(gl.ARRAY_BUFFER, bufV);
    gl.enableVertexAttribArray(loc.p); gl.vertexAttribPointer(loc.p, 3, gl.FLOAT, false, 36, 0);
    gl.enableVertexAttribArray(loc.n); gl.vertexAttribPointer(loc.n, 3, gl.FLOAT, false, 36, 12);
    gl.enableVertexAttribArray(loc.c); gl.vertexAttribPointer(loc.c, 3, gl.FLOAT, false, 36, 24);
    var wire = document.getElementById("wire").checked;
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wire ? bufW : bufI);
    gl.drawElements(wire ? gl.LINES : gl.TRIANGLES, wire ? nWire : nIdx, gl.UNSIGNED_INT, 0);
  }
  var shown = "", busy = false;
  function load() {
    if (busy) return;
    var kind = document.getElementById("kind").value, same = kind === shown; busy = true; if (!same) msg.textContent = "loading " + kind + " ...";
    document.getElementById("legend").style.display = kind === "terrain" ? "block" : "none";
    fetch("/api/mesh.ply?kind=" + kind).then(function (r) {
      if (!r.ok) return r.json().then(function (j) { throw new Error(kind + ": " + (j.state || r.status)); });
      return r.arrayBuffer();
    }).then(function (b) { var m = parsePly(b), view0 = Object.assign({}, cam); upload(m); if (same) cam = view0; shown = kind; msg.textContent = m.nf + " triangles, " + m.nv + " vertices"; draw(); })
      .catch(function (e) { msg.textContent = /unavailable|building/.test(String(e.message)) ? String(e.message) + " (the floor map is empty or terrain.enabled is off; waiting)" : String(e.message || e); }).then(function () { busy = false; });
    if (kind === "terrain") fetch("/api/mesh/status?kind=terrain").then(function (r) { return r.json(); }).then(function (j) {
      var a = (j.info || {}).area_m2 || {}; document.getElementById("area").textContent = Object.keys(a).length ? "  |  m²: " + Object.keys(a).map(function (k) { return k + " " + a[k]; }).join(", ") : "";
    }).catch(function () {});
  }
  setInterval(function () { if (document.getElementById("live").checked && !document.hidden) load(); }, 3000);
  var drag = null;
  cv.addEventListener("pointerdown", function (e) { drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }; cv.setPointerCapture(e.pointerId); });
  cv.addEventListener("pointerup", function () { drag = null; });
  cv.addEventListener("pointermove", function (e) { if (!drag) return; var dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) { var k = cam.dist * 0.002; cam.tx += (-Math.sin(cam.yaw) * dx + Math.cos(cam.yaw) * dy * Math.sin(cam.pitch)) * k;
      cam.ty += (Math.cos(cam.yaw) * dx + Math.sin(cam.yaw) * dy * Math.sin(cam.pitch)) * k; }
    else { cam.yaw -= dx * 0.01; cam.pitch = Math.max(-1.5, Math.min(1.5, cam.pitch + dy * 0.01)); } draw(); });
  cv.addEventListener("wheel", function (e) { e.preventDefault(); cam.dist *= Math.exp(e.deltaY * 0.001); draw(); }, { passive: false });
  cv.addEventListener("contextmenu", function (e) { e.preventDefault(); });
  window.addEventListener("resize", draw);
  document.getElementById("top").onclick = function () { cam.pitch = 1.5; cam.yaw = 0; draw(); };
  document.getElementById("fit").onclick = function () { if (home) { cam = Object.assign({}, home); draw(); } };
  document.getElementById("reload").onclick = load; document.getElementById("kind").onchange = load; document.getElementById("wire").onchange = draw;
  load();
})();
