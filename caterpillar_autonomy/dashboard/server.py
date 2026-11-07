"""Minimal local browser dashboard with camera MJPEG and live status polling."""
import threading, time
from flask import Flask, Response, jsonify, render_template_string

HTML = r"""
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Caterpillar Bot</title><style>
:root{color-scheme:dark;--bg:#10151d;--panel:#192331;--muted:#93a4b8;--line:#29384a;--green:#39c98a;--amber:#e7b45b;--red:#f07178}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#e9f0f7;font:14px Segoe UI,Arial}
header{padding:17px 22px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between}
h1{font-size:19px;margin:0}.sub{color:var(--muted);font-size:12px;margin-top:4px}
main{max-width:1300px;margin:auto;padding:16px;display:grid;grid-template-columns:1.35fr 1fr;gap:13px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px;min-width:0}
h2{font-size:12px;color:#b9c8d8;letter-spacing:.08em;text-transform:uppercase;margin:0 0 12px}
img{width:100%;min-height:220px;object-fit:contain;background:#080b10;border-radius:8px}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:9px}.metric{background:#111a25;padding:11px;border-radius:8px}
.label{font-size:10px;color:var(--muted)}.value{font-size:19px;font-weight:650;margin-top:5px;overflow-wrap:anywhere}
.row{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid var(--line)}
.pill{padding:4px 8px;border-radius:20px;font-size:10px;background:#29384a}.ok{background:#123b30;color:var(--green)}.bad{background:#45242a;color:var(--red)}
.wide{grid-column:1/-1}.muted{color:var(--muted)}
@media(max-width:800px){main{grid-template-columns:1fr}.wide{grid-column:auto}}
</style></head><body>
<header><div><h1>Caterpillar Bot</h1><div class="sub">Autonomy monitor · local dashboard</div></div><div id="link" class="pill">CONNECTING</div></header>
<main>
<section class="card"><h2>Camera / AprilTag feed</h2><img src="/video" alt="Camera feed"></section>
<section class="card"><h2>Mission</h2><div class="grid">
<div class="metric"><div class="label">MODE</div><div class="value" id="mode">—</div></div>
<div class="metric"><div class="label">STATE</div><div class="value" id="state">—</div></div>
<div class="metric"><div class="label">TARGET ID</div><div class="value" id="target">—</div></div>
<div class="metric"><div class="label">DISTANCE</div><div class="value" id="distance">—</div></div>
<div class="metric"><div class="label">BEARING</div><div class="value" id="bearing">—</div></div>
<div class="metric"><div class="label">FILTER VOTES</div><div class="value" id="votes">—</div></div>
</div></section>
<section class="card"><h2>Hardware status</h2><div id="hardware"></div></section>
<section class="card"><h2>Outputs / mechanisms</h2><div class="grid">
<div class="metric"><div class="label">LEFT COMMAND</div><div class="value" id="left">—</div></div>
<div class="metric"><div class="label">RIGHT COMMAND</div><div class="value" id="right">—</div></div>
<div class="metric"><div class="label">EXCAVATION</div><div class="value" id="exc">—</div></div>
<div class="metric"><div class="label">DUMP</div><div class="value" id="dump">—</div></div>
</div></section>
<section class="card wide"><h2>Detected markers</h2><div id="detections" class="muted">Waiting for detections…</div><h2 style="margin-top:14px">Temporary landmark map</h2><pre id="map" class="muted" style="white-space:pre-wrap">No landmarks mapped</pre></section>
</main><script>
const E=id=>document.getElementById(id);
function hardwareRow(n,v){return `<div class="row"><span>${n}</span><span class="pill ${v?'ok':'bad'}">${v?'ONLINE':'MISSING'}</span></div>`}
async function tick(){try{let s=await(await fetch('/api/status',{cache:'no-store'})).json();
E('link').textContent='LIVE';E('link').className='pill ok';
for(let [id,k] of [['mode','mode'],['state','state'],['target','active_id'],['exc','excavation_state'],['dump','dump_state']])E(id).textContent=s[k]??'—';
E('distance').textContent=s.distance_m==null?'—':Number(s.distance_m).toFixed(2)+' m';
E('bearing').textContent=s.bearing_deg==null?'—':Number(s.bearing_deg).toFixed(1)+'°';
E('votes').textContent=(s.filter_votes??0)+' / '+(s.filter_passes??5);
E('left').textContent=s.left_command==null?'—':Number(s.left_command).toFixed(2);
E('right').textContent=s.right_command==null?'—':Number(s.right_command).toFixed(2);
let h=s.hardware||{};E('hardware').innerHTML=hardwareRow('Motor controller ('+(h.motor_backend||'unknown')+')',h.motor)+hardwareRow('Mechanism ESP32',h.mechanism)+hardwareRow('USB camera',h.camera)+hardwareRow('FlySky receiver',h.flysky)+hardwareRow('Encoders',h.encoders)+hardwareRow('IMU',h.imu);
let d=s.detections||{};E('detections').innerHTML=Object.entries(d).map(([id,x])=>`<div class="row"><span>Tag ${id} ${x.held?'· held pose':''}</span><span>${Number(x.distance_m||0).toFixed(2)} m · ${x.votes} passes · ${x.average_frames} frame avg</span></div>`).join('')||'No markers currently detected';
E('map').textContent=JSON.stringify(s.landmark_map||{},null,2);
}catch(e){E('link').textContent='OFFLINE';E('link').className='pill bad'}}
setInterval(tick,350);tick();
</script></body></html>"""

class Dashboard:
    def __init__(self, host="127.0.0.1", port=8765):
        self.host,self.port=host,int(port); self.lock=threading.Lock()
        self.status={"state":"STARTING"}; self.jpeg=None; self.thread=None
        self.app=Flask(__name__)
        @self.app.get("/")
        def index(): return render_template_string(HTML)
        @self.app.get("/api/status")
        def api():
            with self.lock: return jsonify(dict(self.status))
        @self.app.get("/video")
        def video():
            def stream():
                while True:
                    with self.lock: data=self.jpeg
                    if data: yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"+data+b"\r\n"
                    time.sleep(.05)
            return Response(stream(),mimetype="multipart/x-mixed-replace; boundary=frame")
    def start(self):
        if self.thread and self.thread.is_alive(): return
        self.thread=threading.Thread(target=lambda:self.app.run(host=self.host,port=self.port,
            threaded=True,debug=False,use_reloader=False),daemon=True)
        self.thread.start()
        print(f"[DASHBOARD] Open http://{self.host}:{self.port}")
    def update(self,status,frame=None):
        import cv2
        with self.lock:
            self.status=dict(status)
            if frame is not None:
                ok,buf=cv2.imencode(".jpg",frame,[int(cv2.IMWRITE_JPEG_QUALITY),78])
                if ok:self.jpeg=buf.tobytes()
