#!/usr/bin/env python3
"""Minimal zero-dependency web UI & MJPEG + smooth control server for LeKiwi (SO-101 + omni base)."""
import json, math, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from agent import AgentRunner, DEFAULT_MODEL
from base import Base
from camera import CID_EXPOSURE_ABS, CID_EXPOSURE_AUTO, CID_GAIN, CID_SHARPNESS, Camera
from control import move_to
from kinematics import pose
from missions import PARK, RAISE
from so101 import SO101

HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}
POSES = {"home": HOME, "raise": RAISE, "park": PARK}
DEADMAN_S = 0.45
ARM_HZ = 50.0
ARM_VEL, ARM_ACC, JOG_VEL = 45.0, 120.0, 35.0      # deg/s, deg/s^2 for arm joints
GRIP_VEL, GRIP_ACC, GRIP_JOG = 90.0, 240.0, 70.0   # %/s, %/s^2 for gripper

HTML = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>LeKiwi Control</title><style>
*{box-sizing:border-box;user-select:none;-webkit-user-select:none}
body{margin:0;background:#111;color:#eee;font:14px/1.35 system-ui,sans-serif;padding:10px}
.grid{display:grid;grid-template-columns:minmax(280px,1.4fr) minmax(280px,1fr);gap:12px;max-width:1240px;margin:auto}
@media(max-width:780px){.grid{grid-template-columns:1fr}}
.card{background:#1b1b1e;border:1px solid #2c2c32;border-radius:10px;padding:12px}
.cams{display:flex;flex-direction:column;gap:10px}
.cams img{width:100%;border-radius:8px;background:#000;display:block}
.camctl{display:flex;align-items:center;gap:6px;flex-wrap:wrap;margin-top:6px;font-size:11.5px;color:#9da3ae}
.camctl button{padding:4px 8px;font-size:11.5px}
.camctl input[type=range]{width:82px}
.bar{display:flex;justify-content:space-between;flex-wrap:wrap;gap:8px;font:12px monospace;color:#9da3ae;margin-top:8px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:8px 0}
button{background:#2a2b31;color:#eee;border:1px solid #3c3e47;border-radius:8px;padding:12px 8px;font:600 13px system-ui;cursor:pointer;touch-action:none}
button:active,button.on{background:#3b82f6;border-color:#60a5fa}
button.stop{background:#7f1d1d;border-color:#dc2626}
button.stop:active{background:#dc2626}
.row{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0}
.row button{flex:1;padding:9px 6px}
.sl{display:grid;grid-template-columns:96px 1fr 44px;align-items:center;gap:6px;margin:6px 0;font-size:12px}
.jsl{display:grid;grid-template-columns:92px 32px 1fr 32px 44px;align-items:center;gap:6px;margin:6px 0;font-size:12px}
.jog{padding:6px 0;font-size:15px;line-height:1}
input[type=range]{width:100%;accent-color:#3b82f6}
textarea,input[type=text]{width:100%;background:#121215;color:#eee;border:1px solid #3c3e47;border-radius:8px;padding:8px;font:13px/1.35 system-ui,sans-serif;user-select:text;-webkit-user-select:text}
#alog{background:#121215;border:1px solid #2c2c32;border-radius:8px;padding:8px;font:11.5px/1.4 monospace;color:#cbd5e1;max-height:180px;overflow-y:auto;white-space:pre-wrap;margin-top:8px;user-select:text;-webkit-user-select:text}
h3{margin:0 0 6px;font-size:12px;color:#9da3ae;text-transform:uppercase;letter-spacing:.05em}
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
      <h3>Arm &amp; Poses (Hold −/+ or Drag)</h3>
      <div class="row">
        <button onclick="pose('home')">Home</button>
        <button onclick="pose('raise')">Raise</button>
        <button onclick="pose('park')">Park (Off)</button>
        <button class="stop" onclick="api('/api/relax',{})">Relax All</button>
      </div>
      <div id="joints"></div>
    </div>
    <div class="card">
      <h3>AI Task Prompt (OpenRouter Vision)</h3>
      <input id="amodel" type="text" placeholder="model" style="margin-bottom:6px">
      <textarea id="aprompt" rows="2" placeholder="e.g. Look around, find the red cup, and drive closer to it..."></textarea>
      <div class="row">
        <button id="arun" onclick="runAgent()">Run Prompt</button>
        <button class="stop" onclick="api('/api/agent/stop',{})">Stop Agent</button>
      </div>
      <div id="alog">idle</div>
    </div>
  </div>
</div>
<script>
const api=(u,b)=>fetch(u,{method:b?'POST':'GET',headers:b?{'Content-Type':'application/json'}:{},body:b?JSON.stringify(b):undefined}).then(r=>r.json()).catch(()=>null);
const held=new Set(), KEYS={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1]};
let driving=false, dragging=null, moveT=0, jogJoint=null, jogDir=0;
const spdEl=document.getElementById('spd'), spdv=document.getElementById('spdv');
spdEl.oninput=()=>spdv.textContent=Number(spdEl.value).toFixed(2);

function sendDrive(){
  let vx=0,vy=0,om=0,lin=Number(spdEl.value),ang=lin*260;
  for(const k of held){const v=KEYS[k]; if(v){vx+=v[0]*lin; vy+=v[1]*lin; om+=v[2]*ang;}}
  const nz=vx||vy||om;
  if(nz||driving){driving=!!nz; api('/api/drive',{vx,vy,omega:om});}
  document.querySelectorAll('[data-k]').forEach(b=>b.classList.toggle('on',held.has(b.dataset.k)));
}
setInterval(()=>{
  if(driving)sendDrive();
  if(jogJoint&&jogDir)api('/api/jog',{joint:jogJoint,dir:jogDir});
},120);
function stopJog(){if(jogJoint){api('/api/jog',{joint:jogJoint,dir:0}); jogJoint=null; jogDir=0;}}
function stopAll(){held.clear(); driving=false; api('/api/drive',{vx:0,vy:0,omega:0}); stopJog(); sendDrive();}
document.getElementById('stopBtn').onclick=stopAll;
document.querySelectorAll('[data-k]').forEach(b=>{
  const k=b.dataset.k;
  b.onpointerdown=e=>{e.preventDefault(); held.add(k); sendDrive();};
  const up=()=>{if(held.delete(k))sendDrive();};
  b.onpointerup=b.onpointercancel=b.onpointerleave=up;
});
addEventListener('keydown',e=>{
  if(e.target.tagName==='INPUT'||e.target.tagName==='TEXTAREA')return;
  const k=e.key.toLowerCase();
  if(k===' '){e.preventDefault(); stopAll(); return;}
  if(KEYS[k]&&!held.has(k)){e.preventDefault(); held.add(k); sendDrive();}
});
addEventListener('keyup',e=>{const k=e.key.toLowerCase(); if(held.delete(k))sendDrive();});
addEventListener('blur',stopAll);

function pose(name){stopJog(); api('/api/pose',{name});}
async function loadCam(n){
  const c=await api('/api/cam/'+n); if(!c||c.exposure==null)return;
  document.getElementById('ie_'+n).value=c.exposure; document.getElementById('ce_'+n).textContent=(c.exposure/10).toFixed(1);
  if(c.gain!=null){document.getElementById('ig_'+n).value=c.gain; document.getElementById('cg_'+n).textContent=c.gain;}
  if(c.sharpness!=null){document.getElementById('is_'+n).value=c.sharpness; document.getElementById('cs_'+n).textContent=c.sharpness;}
}
let camT=0;
function camSet(n){
  const exp=Number(document.getElementById('ie_'+n).value);
  const gain=Number(document.getElementById('ig_'+n).value);
  const sharp=Number(document.getElementById('is_'+n).value);
  document.getElementById('ce_'+n).textContent=(exp/10).toFixed(1);
  document.getElementById('cg_'+n).textContent=gain;
  document.getElementById('cs_'+n).textContent=sharp;
  const now=Date.now(); if(now-camT<60)return; camT=now;
  api('/api/cam/'+n,{auto:1,exposure:exp,gain:gain,sharpness:sharp});
}
async function camPreset(n,autoMode){
  await api('/api/cam/'+n, autoMode?{auto:3}:{auto:1,exposure:100,gain:40,sharpness:8});
  loadCam(n);
}
async function runAgent(){
  const p=document.getElementById('aprompt').value.trim(), m=document.getElementById('amodel').value.trim();
  if(!p)return;
  const r=await api('/api/agent',{prompt:p,model:m});
  if(r&&r.err)document.getElementById('alog').textContent='Error: '+r.err;
  pollAgent();
}
document.getElementById('aprompt').addEventListener('keydown',e=>{if(e.key==='Enter'&&(e.ctrlKey||e.metaKey)){e.preventDefault(); runAgent();}});
async function pollAgent(){
  const a=await api('/api/agent'); if(!a)return;
  const m=document.getElementById('amodel'); if(!m.value)m.value=a.model;
  const btn=document.getElementById('arun');
  btn.disabled=!!a.running; btn.textContent=a.running?'Running...':'Run Prompt';
  const box=document.getElementById('alog');
  const txt=a.logs.length?a.logs.join('\n'):(a.has_key?'ready ('+a.model+')':'missing OPENROUTER_API_KEY');
  if(box.textContent!==txt){box.textContent=txt; box.scrollTop=box.scrollHeight;}
}
function sendJoint(j,v){
  const now=Date.now();
  if(now-moveT<60)return;
  moveT=now;
  api('/api/move',{[j]:Number(v)});
}
async function init(){
  const info=await api('/api/info'); if(!info)return;
  document.getElementById('cams').innerHTML=info.cams.map(n=>
    `<div><h3>${n}</h3><img src="/${n}.mjpg" alt="${n}">`+
    `<div class="camctl" id="cc_${n}">`+
    `<button onclick="camPreset('${n}',true)">Auto</button>`+
    `<button onclick="camPreset('${n}',false)">Fast 10ms</button>`+
    `<span>Exp <b id="ce_${n}">--</b>ms</span><input id="ie_${n}" type="range" min="10" max="400" step="5" oninput="camSet('${n}')">`+
    `<span>Gain <b id="cg_${n}">--</b></span><input id="ig_${n}" type="range" min="0" max="63" step="1" oninput="camSet('${n}')">`+
    `<span>Sharp <b id="cs_${n}">--</b></span><input id="is_${n}" type="range" min="0" max="31" step="1" oninput="camSet('${n}')">`+
    `</div></div>`
  ).join('')||'<div>No camera</div>';
  for(const n of info.cams) loadCam(n);
  const jd=document.getElementById('joints');
  jd.innerHTML=Object.entries(info.limits).map(([j,[lo,hi]])=>
    `<div class="jsl"><span>${j.replace('_',' ')}</span>`+
    `<button class="jog" data-j="${j}" data-d="-1">−</button>`+
    `<input id="j_${j}" type="range" min="${lo.toFixed(1)}" max="${hi.toFixed(1)}" step="0.5">`+
    `<button class="jog" data-j="${j}" data-d="1">+</button>`+
    `<span id="v_${j}">--</span></div>`
  ).join('');
  for(const j of Object.keys(info.limits)){
    const el=document.getElementById('j_'+j), vl=document.getElementById('v_'+j);
    el.onpointerdown=()=>dragging=j;
    el.onpointerup=el.onpointercancel=()=>{dragging=null; api('/api/move',{[j]:Number(el.value)});};
    el.oninput=()=>{vl.textContent=Number(el.value).toFixed(0)+(j==='gripper'?'%':'°'); sendJoint(j,el.value);};
  }
  document.querySelectorAll('.jog').forEach(b=>{
    const j=b.dataset.j, d=Number(b.dataset.d);
    b.onpointerdown=e=>{e.preventDefault(); jogJoint=j; jogDir=d; b.classList.add('on'); api('/api/jog',{joint:j,dir:d});};
    const up=()=>{b.classList.remove('on'); if(jogJoint===j)stopJog();};
    b.onpointerup=b.onpointercancel=b.onpointerleave=up;
  });
  poll(); pollAgent(); setInterval(poll,400); setInterval(pollAgent,800);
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
    limits = arm.limits()
    drive_ts, driving = [0.0], [False]
    state_lock = threading.Lock()
    arm_goal: dict[str, float] = {}
    arm_cmd: dict[str, float] = {}
    arm_vel: dict[str, float] = {}
    jog_dir: dict[str, int] = {}
    jog_ts: dict[str, float] = {}
    stop_bg = threading.Event()

    def _clear_arm():
        with state_lock:
            arm_goal.clear(); arm_cmd.clear(); arm_vel.clear(); jog_dir.clear(); jog_ts.clear()

    agent = AgentRunner(arm, base, cams, lock, on_preempt=_clear_arm)

    def _bg_loop():
        dt = 1.0 / ARM_HZ
        next_t = time.monotonic()
        while not stop_bg.is_set():
            now = time.monotonic()
            # Base deadman watchdog
            if driving[0] and (now - drive_ts[0]) > DEADMAN_S:
                with lock:
                    if driving[0] and (now - drive_ts[0]) > DEADMAN_S:
                        try: base.stop()
                        except Exception: pass
                        driving[0] = False

            # Smooth acceleration-limited arm interpolator (sliders + hold-to-jog)
            with state_lock:
                for j in list(jog_dir):
                    if jog_dir[j] and (now - jog_ts.get(j, 0.0)) > DEADMAN_S:
                        jog_dir[j] = 0
                active = set(arm_goal) | set(jog_dir) | {j for j, v in arm_vel.items() if abs(v) > 0.5}
                need_init = [j for j in active if j not in arm_cmd]
            if need_init:
                with lock:
                    cur = arm.read(need_init)
                with state_lock:
                    for j, val in cur.items():
                        arm_cmd.setdefault(j, val)
                        arm_vel.setdefault(j, 0.0)
            out: dict[str, float] = {}
            with state_lock:
                for j in active:
                    if j not in arm_cmd:
                        continue
                    lo, hi = limits[j]
                    vmax, amax, jvel = (GRIP_VEL, GRIP_ACC, GRIP_JOG) if j == "gripper" else (ARM_VEL, ARM_ACC, JOG_VEL)
                    pos, vel = arm_cmd[j], arm_vel.get(j, 0.0)
                    if j in jog_dir:
                        d = jog_dir[j]
                        v_des = d * jvel
                        dv = max(-amax * dt, min(amax * dt, v_des - vel))
                        vel += dv
                        pos = max(lo, min(hi, pos + vel * dt))
                        if (pos <= lo and vel < 0) or (pos >= hi and vel > 0):
                            vel = 0.0
                        arm_cmd[j], arm_vel[j] = pos, vel
                        out[j] = pos
                        if d == 0 and abs(vel) < 0.5:
                            arm_vel[j] = 0.0; jog_dir.pop(j, None); arm_cmd.pop(j, None)
                    elif j in arm_goal:
                        err = arm_goal[j] - pos
                        if abs(err) < 0.25 and abs(vel) < 2.0:
                            pos, vel = arm_goal.pop(j), 0.0
                            arm_cmd.pop(j, None); arm_vel.pop(j, None)
                            out[j] = pos
                        else:
                            v_lim = min(vmax, math.sqrt(2.0 * amax * abs(err)))
                            v_des = math.copysign(v_lim, err)
                            vel += max(-amax * dt, min(amax * dt, v_des - vel))
                            nxt = pos + vel * dt
                            if (err > 0 and nxt > arm_goal[j]) or (err < 0 and nxt < arm_goal[j]):
                                nxt, vel = arm_goal[j], 0.0
                            arm_cmd[j], arm_vel[j] = max(lo, min(hi, nxt)), vel
                            out[j] = arm_cmd[j]
            if out:
                with lock:
                    try: arm.move(out)
                    except Exception: pass

            next_t += dt
            rem = next_t - time.monotonic()
            if rem > 0:
                stop_bg.wait(rem)
            else:
                next_t = time.monotonic()

    threading.Thread(target=_bg_loop, daemon=True).start()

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
                self._json({"cams": list(cams), "limits": limits, "base": has_base[0], "model": DEFAULT_MODEL})
            elif p == "api/agent":
                self._json(agent.status())
            elif p.startswith("api/cam/") and (c := cams.get(p[8:])):
                self._json({
                    "auto": c.get_ctrl(CID_EXPOSURE_AUTO),
                    "exposure": c.get_ctrl(CID_EXPOSURE_ABS),
                    "gain": c.get_ctrl(CID_GAIN),
                    "sharpness": c.get_ctrl(CID_SHARPNESS),
                })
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
                    with state_lock:
                        for j, v in body.items():
                            if j in limits:
                                lo, hi = limits[j]
                                jog_dir.pop(j, None)
                                arm_goal[j] = max(lo, min(hi, float(v)))
                    self._json({"ok": True})
                elif p == "api/jog":
                    j, d = body.get("joint"), int(body.get("dir", 0))
                    if j in limits:
                        with state_lock:
                            arm_goal.pop(j, None)
                            jog_dir[j] = max(-1, min(1, d))
                            jog_ts[j] = time.monotonic()
                    self._json({"ok": True})
                elif p == "api/pose" and (name := body.get("name")) in POSES:
                    _clear_arm()
                    with lock:
                        move_to(arm, POSES[name], duration=1.8)
                        if name == "park": arm.torque(False)
                    self._json({"ok": True})
                elif p == "api/relax":
                    agent.stop()
                    _clear_arm()
                    with lock:
                        arm.torque(False)
                        if has_base[0]: base.stop(release=True)
                        driving[0] = False
                    self._json({"ok": True})
                elif p == "api/agent":
                    agent.start(str(body.get("prompt", "")), body.get("model"))
                    self._json({"ok": True})
                elif p == "api/agent/stop":
                    agent.stop()
                    self._json({"ok": True})
                elif p.startswith("api/cam/") and (c := cams.get(p[8:])):
                    if "auto" in body: c.set_ctrl(CID_EXPOSURE_AUTO, int(body["auto"]))
                    if "exposure" in body:
                        c.set_ctrl(CID_EXPOSURE_AUTO, 1)
                        c.set_ctrl(CID_EXPOSURE_ABS, int(body["exposure"]))
                    if "gain" in body: c.set_ctrl(CID_GAIN, int(body["gain"]))
                    if "sharpness" in body: c.set_ctrl(CID_SHARPNESS, int(body["sharpness"]))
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
        agent.stop()
        stop_bg.set()
        orig_close()
    httpd.server_close = _close
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd
