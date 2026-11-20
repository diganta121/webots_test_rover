"""Minimal mobile-friendly local dashboard with telemetry and a remote STOP latch."""
import threading,time
from flask import Flask,Response,jsonify,render_template_string

HTML=r'''<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Caterpillar Rover</title><style>
:root{color-scheme:dark;--bg:#10151d;--panel:#192331;--muted:#9aabbe;--line:#2c3a4c;--red:#f07178;--green:#39c98a;--amber:#e7b45b}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#e9f0f7;font:14px system-ui,Segoe UI,Arial}header{padding:14px 16px;border-bottom:1px solid var(--line);display:flex;gap:10px;justify-content:space-between;align-items:center;flex-wrap:wrap}h1{font-size:18px;margin:0}.sub{color:var(--muted);font-size:12px}main{max-width:1250px;margin:auto;padding:12px;display:grid;grid-template-columns:1.2fr 1fr;gap:12px}.card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:13px;min-width:0}h2{font-size:11px;color:#bdcbd9;letter-spacing:.08em;text-transform:uppercase;margin:0 0 10px}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}.metric{background:#111a25;padding:10px;border-radius:8px;min-width:0}.label{font-size:10px;color:var(--muted)}.value{font-size:18px;font-weight:650;margin-top:4px;overflow-wrap:anywhere}.row{display:flex;justify-content:space-between;gap:8px;padding:7px 0;border-bottom:1px solid var(--line);overflow-wrap:anywhere}.wide{grid-column:1/-1}img{width:100%;min-height:170px;object-fit:contain;background:#080b10;border-radius:8px}.pill{padding:4px 8px;border-radius:20px;font-size:10px;background:#29384a}.ok{background:#123b30;color:var(--green)}.bad{background:#45242a;color:var(--red)}button{border:0;border-radius:8px;background:#b52d3c;color:white;font-weight:800;padding:12px 18px;font-size:15px}pre{white-space:pre-wrap;word-break:break-word;color:var(--muted)}@media(max-width:760px){main{grid-template-columns:1fr}.wide{grid-column:auto}}
</style></head><body><header><div><h1>Caterpillar Rover</h1><div class="sub">Local telemetry · dashboard STOP is latched until process restart</div></div><div style="display:flex;gap:10px;align-items:center"><span id="link" class="pill">CONNECTING</span><button onclick="stopBot()">STOP ROBOT</button></div></header>
<main><section class="card"><h2>Camera / AprilTag</h2><img src="/video" alt="Camera feed"></section><section class="card"><h2>Mission</h2><div class="grid"><div class="metric"><div class="label">RC MODE</div><div class="value" id="mode">—</div></div><div class="metric"><div class="label">MISSION</div><div class="value" id="state">—</div></div><div class="metric"><div class="label">CYCLE</div><div class="value" id="cycle">—</div></div><div class="metric"><div class="label">TARGET</div><div class="value" id="target">—</div></div><div class="metric"><div class="label">DISTANCE</div><div class="value" id="distance">—</div></div><div class="metric"><div class="label">BEARING</div><div class="value" id="bearing">—</div></div></div></section>
<section class="card"><h2>Hardware / health</h2><div id="hardware"></div><pre id="health"></pre></section><section class="card"><h2>Motion / mechanism</h2><div class="grid"><div class="metric"><div class="label">LEFT CMD</div><div class="value" id="left">—</div></div><div class="metric"><div class="label">RIGHT CMD</div><div class="value" id="right">—</div></div><div class="metric"><div class="label">MECHANISM</div><div class="value" id="mech">—</div></div><div class="metric"><div class="label">SAFETY</div><div class="value" id="safety">—</div></div></div></section>
<section class="card wide"><h2>Events / errors</h2><pre id="errors">No errors reported</pre></section></main><script>
const E=id=>document.getElementById(id);function row(n,v){return `<div class="row"><span>${n}</span><span class="pill ${v?'ok':'bad'}">${v?'OK':'MISSING'}</span></div>`}
async function tick(){try{const s=await(await fetch('/api/status',{cache:'no-store'})).json();E('link').textContent='LIVE';E('link').className='pill ok';for(const [id,k] of [['mode','mode'],['state','mission_state'],['cycle','cycle'],['target','active_id'],['mech','mechanism_state'],['safety','safety_state']])E(id).textContent=s[k]??'—';E('distance').textContent=s.distance_m==null?'—':Number(s.distance_m).toFixed(2)+' m';E('bearing').textContent=s.bearing_deg==null?'—':Number(s.bearing_deg).toFixed(1)+'°';E('left').textContent=Number(s.left_command||0).toFixed(3);E('right').textContent=Number(s.right_command||0).toFixed(3);const h=s.hardware||{};E('hardware').innerHTML=row('Motor ESP32',h.motor)+row('Mechanism ESP32',h.mechanism)+row('Camera',h.camera)+row('LiDAR serial',h.lidar)+row('IMU',h.imu);E('health').textContent=JSON.stringify(s.estimator||{},null,2);E('errors').textContent=(s.errors||[]).join('\n')||'No errors reported';}catch(e){E('link').textContent='OFFLINE';E('link').className='pill bad'}}
async function stopBot(){try{await fetch('/api/stop',{method:'POST'});alert('STOP request sent');}catch(e){alert('STOP request failed; use physical E-stop');}}setInterval(tick,500);tick();</script></body></html>'''

class Dashboard:
    def __init__(self,host='127.0.0.1',port=8765):
        self.host,self.port=host,int(port);self.lock=threading.Lock();self.status={'state':'STARTING'};self.jpeg=None;self.thread=None;self.stop_requested=False;self.retry_requested=False
        self.app=Flask(__name__)
        @self.app.get('/')
        def index():return render_template_string(HTML)
        @self.app.get('/api/status')
        def api():
            with self.lock:return jsonify(dict(self.status))
        @self.app.post('/api/stop')
        def api_stop():
            with self.lock:self.stop_requested=True
            return jsonify({'accepted':True})
        @self.app.post('/api/retry-search')
        def api_retry():
            with self.lock:self.retry_requested=True
            return jsonify({'accepted':True})
        @self.app.get('/video')
        def video():
            def stream():
                while True:
                    with self.lock:data=self.jpeg
                    if data:yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+data+b'\r\n'
                    time.sleep(.08)
            return Response(stream(),mimetype='multipart/x-mixed-replace; boundary=frame')
    def start(self):
        if self.thread and self.thread.is_alive():return
        self.thread=threading.Thread(target=lambda:self.app.run(host=self.host,port=self.port,threaded=True,debug=False,use_reloader=False),daemon=True);self.thread.start()
        print(f'[DASHBOARD] http://{self.host}:{self.port}')
    def consume_stop(self):
        with self.lock:v=self.stop_requested;self.stop_requested=False;self.retry_requested=False
        return v
    def consume_retry(self):
        with self.lock:v=self.retry_requested;self.retry_requested=False
        return v
    def update(self,status,frame=None):
        import cv2
        with self.lock:
            self.status=dict(status)
            if frame is not None:
                ok,buf=cv2.imencode('.jpg',frame,[int(cv2.IMWRITE_JPEG_QUALITY),75])
                if ok:self.jpeg=buf.tobytes()
