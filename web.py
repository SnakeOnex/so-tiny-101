#!/usr/bin/env python3
"""Minimal zero-dependency web UI & MJPEG + control server for LeKiwi (SO-101 + omni base)."""
import json, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from base import Base
from camera import Camera
from control import move_to
from kinematics import pose
from missions import PARK, RAISE
from so101 import SO101

HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}
POSES = {"home": HOME, "raise": RAISE, "park": PARK}
DEADMAN_S = 0.45

HTML = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>LeKiwi Control</title><style>
*{box-sizing:border-box;user-select:none;-webkit-user-select:none}
body{margin:0;background:#111;color:#eee;font:14px/1.35 system-ui,sans-serif;padding:10px}
.grid{display:grid;grid-template-columns:minmax(280px,1.4fr) minmax(260px,1fr);gap:12px;max-width:1200px;margin:auto}
@media(max-width:760px){.grid{grid-template-columns:1fr}}
.card{background:#1b1b1e;border:1px solid #2c2c32;border-radius:10px;padding:12px}
.cams{display:flex;flex-direction:column;gap:8px}
.cams img{width:100%;border-radius:8px;background:#000;display:block}
.bar{display:flex;justify-content:space-between;flex-wrap:wrap;gap:8px;font:12px monospace;color:#9da3ae;margin-top:8px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:8px 0}
button{background:#2a2b31;color:#eee;border:1px solid #3c3e47;border-radius:8px;padding:12px 8px;font:600 13px system-ui;cursor:pointer;touch-action:none}
button:active,button.on{background:#3b82f6;border-color:#60a5fa}
button.stop{background:#7f1d1d;border-color:#dc2626}
button.stop:active{background:#dc2626}
.row{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0}
.row button{flex:1;padding:9px 6px}
.sl{display:grid;grid-template-columns:108px 1fr 48px;align-items:center;gap:8px;margin:6px 0;font-size:12px}
input[type=range]{width:100%;accent-color:#3b82f6}
h3{margin:0 0 8px;font-size:13px;color:#9da3ae;text-transform:uppercase;letter-spacing:.05em}
</style></head><body>
<div class="grid">
  <div class="card">
    <div class="cams" id="cams"></div>
    <div class="bar"><span id="st">connecting...</span><span id="hw"></span></div>
  </div>
  <div style="display:flex;flex-direction:column;gap:12px">
    <div class="card">
      <h3>Base Drive (WASD + Q/E, Space=Stop)</h3>
      <div class="pad">
        <button data-k="q">↺ Q</button><button data-k="w">↑ W</button><button data-k="e">↻ E</button>
        <button data-k="a">← A</button><button class="stop" id="stopBtn">STOP</button><button data-k="d">→ D</button>
        <div></div><button data-k="s">↓ S</button><div></div>
      </div>
      <div class="sl"><span>Speed</span><input id="spd" type="range" min="0.06" max="0.35" step="0.02" value="0.18"><span id="spdv">0.18</span></div>
    </div>
    <div class="card">
      <h3>Arm &amp; Poses</h3>
      <div class="row">
        <button onclick="pose('home')">Home</button>
        <button onclick="pose('raise')">Raise</button>
        <button onclick="pose('park')">Park (Off)</button>
        <button class="stop" onclick="api('/api/relax',{})">Relax All</button>
      </div>
      <div id="joints"></div>
    </div>
  </div>
</div>
<script>
const api=(u,b)=>fetch(u,{method:b?'POST':'GET',headers:b?{'Content-Type':'application/json'}:{},body:b?JSON.stringify(b):undefined}).then(r=>r.json()).catch(()=>null);
const held=new Set(), KEYS={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1]};
let driving=false, dragging=null, moveT=0;
const spdEl=document.getElementById('spd'), spdv=document.getElementById('spdv');
spdEl.oninput=()=>spdv.textContent=Number(spdEl.value).toFixed(2);

function sendDrive(){
  let vx=0,vy=0,om=0,lin=Number(spdEl.value),ang=lin*260;
  for(const k of held){const v=KEYS[k]; if(v){vx+=v[0]*lin; vy+=v[1]*lin; om+=v[2]*ang;}}
  const nz=vx||vy||om;
  if(nz||driving){driving=!!nz; api('/api/drive',{vx,vy,omega:om});}
  document.querySelectorAll('[data-k]').forEach(b=>b.classList.toggle('on',held.has(b.dataset.k)));
}
setInterval(()=>{if(driving)sendDrive();},120);
function stopAll(){held.clear(); driving=false; api('/api/drive',{vx:0,vy:0,omega:0}); sendDrive();}
document.getElementById('stopBtn').onclick=stopAll;
document.querySelectorAll('[data-k]').forEach(b=>{
  const k=b.dataset.k;
  b.onpointerdown=e=>{e.preventDefault(); held.add(k); sendDrive();};
  const up=()=>{if(held.delete(k))sendDrive();};
  b.onpointerup=b.onpointercancel=b.onpointerleave=up;
});
addEventListener('keydown',e=>{
  if(e.target.tagName==='INPUT')return;
  const k=e.key.toLowerCase();
  if(k===' '){e.preventDefault(); stopAll(); return;}
  if(KEYS[k]&&!held.has(k)){e.preventDefault(); held.add(k); sendDrive();}
});
addEventListener('keyup',e=>{const k=e.key.toLowerCase(); if(held.delete(k))sendDrive();});
addEventListener('blur',stopAll);

function pose(name){api('/api/pose',{name});}
function sendJoint(j,v){
  const now=Date.now();
  if(now-moveT<45)return;
  moveT=now;
  api('/api/move',{[j]:Number(v)});
}
async function init(){
  const info=await api('/api/info'); if(!info)return;
  document.getElementById('cams').innerHTML=info.cams.map(n=>`<div><h3>${n}</h3><img src="/${n}.mjpg" alt="${n}"></div>`).join('')||'<div>No camera</div>';
  const jd=document.getElementById('joints');
  jd.innerHTML=Object.entries(info.limits).map(([j,[lo,hi]])=>
    `<div class="sl"><span>${j.replace('_',' ')}</span><input id="j_${j}" type="range" min="${lo.toFixed(1)}" max="${hi.toFixed(1)}" step="0.5"><span id="v_${j}">--</span></div>`
  ).join('');
  for(const j of Object.keys(info.limits)){
    const el=document.getElementById('j_'+j), vl=document.getElementById('v_'+j);
    el.onpointerdown=()=>dragging=j;
    el.onpointerup=el.onpointercancel=()=>{dragging=null; api('/api/move',{[j]:Number(el.value)});};
    el.oninput=()=>{vl.textContent=Number(el.value).toFixed(0)+(j==='gripper'?'%':'°'); sendJoint(j,el.value);};
  }
  poll(); setInterval(poll,500);
}
async function poll(){
  const s=await api('/api/state'); if(!s||s.err||s.busy)return;
  document.getElementById('st').textContent=`tip (${(s.pose.x*1000).toFixed(0)}, ${(s.pose.y*1000).toFixed(0)}, ${(s.pose.z*1000).toFixed(0)})mm  pitch ${s.pose.pitch.toFixed(0)}°`;
  document.getElementById('hw').textContent=`${s.volt.toFixed(1)}V  ${s.temp}C`+(s.base?'  base:OK':'  base:OFF');
  for(const [j,v] of Object.entries(s.q)){
    if(dragging===j)continue;
    const el=document.getElementById('j_'+j), vl=document.getElementById('v_'+j);
    if(el){el.value=v; vl.textContent=v.toFixed(0)+(j==='gripper'?'%':'°');}
  }
}
init();
</script></body></html>"""


def start_web(arm: SO101, cams: dict[str, Camera], lock: threading.Lock, port: int = 8080) -> ThreadingHTTPServer | None:
    if port <= 0:
        return None
    base = Base(arm)
    has_base = [False]
    with lock:
        has_base[0] = base.present()
    drive_ts, driving = [0.0], [False]
    stop_wd = threading.Event()

    def _watchdog():
        while not stop_wd.wait(0.1):
            if driving[0] and (time.monotonic() - drive_ts[0]) > DEADMAN_S:
                with lock:
                    if driving[0] and (time.monotonic() - drive_ts[0]) > DEADMAN_S:
                        try: base.stop()
                        except Exception: pass
                        driving[0] = False

    threading.Thread(target=_watchdog, daemon=True).start()
    limits = arm.limits()

    class _H(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
        def _send(self, code: int, ctype: str, body: bytes):
            self.send_response(code); self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        def _json(self, obj: dict, code: int = 200):
            self._send(code, "application/json", json.dumps(obj).encode())
        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length", "0"))
            return json.loads(self.rfile.read(n) or b"{}")

        def do_GET(self):
            p = self.path.split("?", 1)[0].strip("/")
            if not p:
                self._send(200, "text/html; charset=utf-8", HTML.encode())
            elif p == "api/info":
                self._json({"cams": list(cams), "limits": limits, "base": has_base[0]})
            elif p == "api/state":
                if not lock.acquire(timeout=0.15):
                    self._json({"busy": True}); return
                try:
                    st = arm.state()
                finally:
                    lock.release()
                q = {j: s["pos"] for j, s in st.items()}
                self._json({
                    "q": q, "pose": pose(q), "base": has_base[0],
                    "volt": min(s["volt"] for s in st.values()),
                    "temp": max(s["temp"] for s in st.values()),
                })
            elif p.endswith(".jpg") and (c := cams.get(p[:-4])):
                self._send(200, "image/jpeg", c.snap())
            elif p.endswith(".mjpg") and (c := cams.get(p[:-5])):
                self.send_response(200); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame"); self.end_headers()
                try:
                    while True:
                        jpg = c.snap()
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError, RuntimeError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            p, body = self.path.split("?", 1)[0].strip("/"), self._body()
            try:
                if p == "api/drive":
                    vx = max(-0.4, min(0.4, float(body.get("vx", 0))))
                    vy = max(-0.4, min(0.4, float(body.get("vy", 0))))
                    om = max(-90.0, min(90.0, float(body.get("omega", 0))))
                    with lock:
                        if not has_base[0]: has_base[0] = base.present()
                        if has_base[0]:
                            if vx or vy or om:
                                base.drive(vx, vy, om); drive_ts[0] = time.monotonic(); driving[0] = True
                            else:
                                base.stop(); driving[0] = False
                    self._json({"ok": True})
                elif p == "api/move":
                    goals = {j: float(v) for j, v in body.items() if j in limits}
                    with lock:
                        applied = arm.move(goals)
                    self._json({"ok": True, "applied": applied})
                elif p == "api/pose" and (name := body.get("name")) in POSES:
                    with lock:
                        move_to(arm, POSES[name], duration=1.8)
                        if name == "park": arm.torque(False)
                    self._json({"ok": True})
                elif p == "api/relax":
                    with lock:
                        arm.torque(False)
                        if has_base[0]: base.stop(release=True)
                        driving[0] = False
                    self._json({"ok": True})
                else:
                    self._json({"err": "unknown endpoint"}, 404)
            except Exception as e:
                self._json({"err": str(e)}, 500)

    class _S(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True
    httpd = _S(("0.0.0.0", port), _H)
    orig_close = httpd.server_close
    def _close():
        stop_wd.set()
        orig_close()
    httpd.server_close = _close
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd
