#!/usr/bin/env python3
"""Minimal zero-dependency OpenRouter vision + tool-calling agent for LeKiwi (SO-101 + base)."""
import base64, json, os, pathlib, threading, time, urllib.error, urllib.request
from base import Base, drive_for
from camera import Camera
from control import move_to
from kinematics import ik_check, pose
from missions import PARK, RAISE
from so101 import SO101

DEFAULT_MODEL = os.environ.get("SO101_MODEL", "deepseek/deepseek-v4.1-flash-1214")
DEFAULT_MAX_STEPS = int(os.environ.get("SO101_MAX_STEPS", "40"))
API_URL = "https://openrouter.ai/api/v1/chat/completions"
HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}
POSES = {"home": HOME, "raise": RAISE, "park": PARK}

SYSTEM_PROMPT = (
    "You control LeKiwi, a 3-wheel holonomic mobile robot with a 5-DOF SO-101 arm + gripper.\n"
    "You receive live JPEG images from the front-facing 'base' camera and the 'wrist' camera, plus telemetry.\n"
    "Coordinate frame (base_link): +X forward, +Y left, +Z up. Base drive: vx m/s (+fwd), vy m/s (+left), omega deg/s (+CCW).\n"
    "Arm joints: shoulder_pan (-left/+right), shoulder_lift, elbow_flex, wrist_flex, wrist_roll (deg), gripper (0%=closed, 100%=open).\n"
    "Typical reachable IK workspace when pitching down (-45..-90 deg): x=0.14..0.26m, y=-0.18..0.18m, z=0.02..0.24m; for quick camera aiming, move_joints is often easier.\n"
    "Move cautiously in small increments, verify with fresh camera images after moving, and stop with a brief summary when done."
)

TOOLS = [
    {"type": "function", "function": {
        "name": "drive", "description": "Drive the omni base smoothly for `seconds` (max 4s).",
        "parameters": {"type": "object", "properties": {
            "vx": {"type": "number", "description": "Forward velocity m/s (-0.35..0.35)"},
            "vy": {"type": "number", "description": "Left strafe velocity m/s (-0.35..0.35)"},
            "omega": {"type": "number", "description": "CCW rotation deg/s (-90..90)"},
            "seconds": {"type": "number", "description": "Duration in seconds (0.1..4.0)"},
        }, "required": ["vx", "vy", "omega", "seconds"]},
    }},
    {"type": "function", "function": {
        "name": "pose", "description": "Move arm smoothly to a named pose: home, raise, or park (folds & torque off).",
        "parameters": {"type": "object", "properties": {
            "name": {"type": "string", "enum": ["home", "raise", "park"]},
        }, "required": ["name"]},
    }},
    {"type": "function", "function": {
        "name": "move_joints", "description": "Smoothly move one or more joints (deg; gripper 0..100%).",
        "parameters": {"type": "object", "properties": {
            "targets": {"type": "object", "additionalProperties": {"type": "number"}},
            "duration": {"type": "number", "description": "Move duration in seconds (default 1.2)"},
        }, "required": ["targets"]},
    }},
    {"type": "function", "function": {
        "name": "goto", "description": "Move gripper tip via IK to (x,y,z) meters in base_link.",
        "parameters": {"type": "object", "properties": {
            "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"},
            "pitch": {"type": "number", "description": "Pitch deg (-90=down, 0=horiz, optional)"},
            "duration": {"type": "number", "description": "Move duration s (default 1.5)"},
        }, "required": ["x", "y", "z"]},
    }},
    {"type": "function", "function": {
        "name": "grip", "description": "Set gripper opening (0=closed, 100=open).",
        "parameters": {"type": "object", "properties": {"pct": {"type": "number"}}, "required": ["pct"]},
    }},
    {"type": "function", "function": {
        "name": "snap", "description": "Capture fresh camera images and telemetry without moving.",
        "parameters": {"type": "object", "properties": {}},
    }},
    {"type": "function", "function": {
        "name": "relax", "description": "Disable torque on arm and stop/release base wheels.",
        "parameters": {"type": "object", "properties": {}},
    }},
]


def load_api_key() -> str:
    if k := os.environ.get("OPENROUTER_API_KEY", "").strip():
        return k
    env_p = pathlib.Path(__file__).with_name(".env")
    if env_p.is_file():
        for line in env_p.read_text().splitlines():
            line = line.strip()
            if line.startswith("OPENROUTER_API_KEY="):
                return line.split("=", 1)[1].strip().strip("\"'")
    auth_p = pathlib.Path.home() / ".pi/agent/auth.json"
    if auth_p.is_file():
        try:
            ent = json.loads(auth_p.read_text()).get("openrouter", {})
            if isinstance(ent, dict) and ent.get("key"):
                return str(ent["key"]).strip()
        except Exception:
            pass
    return ""


def _chat(api_key: str, model: str, messages: list[dict]) -> dict:
    payload = json.dumps({"model": model, "messages": messages, "tools": TOOLS, "tool_choice": "auto"}).encode()
    req = urllib.request.Request(API_URL, data=payload, headers={
        "Authorization": f"Bearer {api_key}",
        "Content-Type": "application/json",
        "HTTP-Referer": "https://github.com/SnakeOnex/so-tiny-101",
        "X-Title": "so-tiny-101 LeKiwi",
    })
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        raise RuntimeError(f"OpenRouter HTTP {e.code}: {e.read().decode(errors='replace')[:300]}") from e


class AgentRunner:
    """Single-task background vision+tool agent sharing SO101, Base, Cameras, and bus_lock."""

    def __init__(self, arm: SO101, base: Base, cams: dict[str, Camera], lock: threading.Lock, on_preempt=None):
        self.arm, self.base, self.cams, self.lock = arm, base, cams, lock
        self.on_preempt = on_preempt
        self._mu = threading.Lock()
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self.running = False
        self.model = DEFAULT_MODEL
        self.logs: list[str] = []

    def _log(self, msg: str) -> None:
        with self._mu:
            self.logs.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
            if len(self.logs) > 200:
                self.logs = self.logs[-200:]

    def status(self) -> dict:
        with self._mu:
            return {"running": self.running, "model": self.model, "has_key": bool(load_api_key()), "logs": list(self.logs)}

    def stop(self) -> None:
        self._cancel.set()
        with self.lock:
            try: self.base.stop()
            except Exception: pass
        self._log("Stop requested.")

    def start(self, prompt: str, model: str | None = None, max_steps: int = DEFAULT_MAX_STEPS) -> None:
        if not prompt.strip():
            raise ValueError("Empty prompt")
        api_key = load_api_key()
        if not api_key:
            raise RuntimeError("No OPENROUTER_API_KEY configured (.env or env var).")
        with self._mu:
            if self.running:
                raise RuntimeError("Agent is already running; stop it first.")
            self.running = True
            self.model = (model or DEFAULT_MODEL).strip() or DEFAULT_MODEL
            self.logs = []
            self._cancel.clear()
        if self.on_preempt:
            self.on_preempt()
        self._thread = threading.Thread(target=self._run, args=(api_key, self.model, prompt.strip(), max_steps), daemon=True)
        self._thread.start()

    def _obs_parts(self, label: str) -> list[dict]:
        with self.lock:
            st = self.arm.state()
        q = {j: round(s["pos"], 1) for j, s in st.items()}
        p = pose(q)
        text = (
            f"{label}\nTip: x={p['x']:+.3f}m y={p['y']:+.3f}m z={p['z']:+.3f}m pitch={p['pitch']:+.1f}° "
            f"| Volt={min(s['volt'] for s in st.values()):.1f}V | Joints: {json.dumps(q)}"
        )
        parts: list[dict] = [{"type": "text", "text": text}]
        for name, cam in self.cams.items():
            try:
                jpg = cam.snap(timeout=1.5)
                b64 = base64.b64encode(jpg).decode("ascii")
                parts.append({"type": "text", "text": f"Camera '{name}':"})
                parts.append({"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}})
            except Exception as e:
                parts.append({"type": "text", "text": f"Camera '{name}' error: {e}"})
        return parts

    def _exec(self, name: str, args: dict) -> str:
        if self._cancel.is_set():
            return "cancelled"
        if name == "snap":
            return "captured fresh images"
        if name == "drive":
            vx = max(-0.35, min(0.35, float(args.get("vx", 0))))
            vy = max(-0.35, min(0.35, float(args.get("vy", 0))))
            om = max(-90.0, min(90.0, float(args.get("omega", 0))))
            sec = max(0.1, min(4.0, float(args.get("seconds", 0.5))))
            with self.lock:
                if not self.base.present():
                    return "error: base wheels not responding"
                drive_for(self.base, vx, vy, om, sec)
            return f"drove vx={vx:+.2f} vy={vy:+.2f} omega={om:+.0f} for {sec:.2f}s"
        if name == "pose":
            pn = str(args.get("name", ""))
            if pn not in POSES:
                return f"error: unknown pose {pn}"
            with self.lock:
                move_to(self.arm, POSES[pn], duration=1.6)
                if pn == "park":
                    self.arm.torque(False)
            return f"moved to pose '{pn}'"
        if name == "move_joints":
            t = args.get("targets") or {}
            dur = max(0.3, min(4.0, float(args.get("duration", 1.2))))
            lim = self.arm.limits()
            goals = {j: max(lim[j][0], min(lim[j][1], float(v))) for j, v in t.items() if j in lim}
            if not goals:
                return "error: no valid joints"
            with self.lock:
                move_to(self.arm, goals, duration=dur)
            return f"moved joints {goals}"
        if name == "goto":
            xyz = (float(args["x"]), float(args["y"]), float(args["z"]))
            pitch = None if args.get("pitch") is None else float(args["pitch"])
            dur = max(0.4, min(4.0, float(args.get("duration", 1.5))))
            with self.lock:
                q0, lim = self.arm.read(), self.arm.limits()
                res = ik_check(xyz, q0, pitch=pitch, limits=lim)
                if not res["ok"]:
                    alt = ik_check(xyz, None, pitch=pitch, limits=lim)
                    if alt["ok"] or alt["pos_err_mm"] < res["pos_err_mm"]:
                        res = alt
                if not res["ok"]:
                    return (f"error: unreachable {xyz} pitch={pitch} (err={res['pos_err_mm']:.1f}mm). "
                            "Tip: downward-pitch workspace is roughly x=0.14..0.26m, z=0.02..0.24m, or use move_joints.")
                move_to(self.arm, res["q"], duration=dur)
            return f"moved tip to {xyz} (err={res['pos_err_mm']:.1f}mm)"
        if name == "grip":
            pct = max(0.0, min(100.0, float(args.get("pct", 0))))
            with self.lock:
                move_to(self.arm, {"gripper": pct}, duration=0.8, max_speed=150.0)
            return f"gripper -> {pct:.0f}%"
        if name == "relax":
            with self.lock:
                self.arm.torque(False)
                try: self.base.stop(release=True)
                except Exception: pass
            return "torque OFF on arm & base"
        return f"error: unknown tool {name}"

    def _run(self, api_key: str, model: str, prompt: str, max_steps: int) -> None:
        self._log(f"Task ({model}): {prompt}")
        try:
            messages: list[dict] = [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": [{"type": "text", "text": f"Task: {prompt}"}] + self._obs_parts("Initial observation:")},
            ]
            for step in range(1, max_steps + 1):
                if self._cancel.is_set():
                    self._log("Cancelled.")
                    return
                resp = _chat(api_key, model, messages)
                msg = resp["choices"][0]["message"]
                if content := (msg.get("content") or "").strip():
                    self._log(f"Model: {content}")
                tcalls = msg.get("tool_calls") or []
                messages.append({"role": "assistant", "content": msg.get("content") or "", **({"tool_calls": tcalls} if tcalls else {})})
                if not tcalls:
                    self._log("Done.")
                    return
                for tc in tcalls:
                    if self._cancel.is_set():
                        self._log("Cancelled.")
                        return
                    fn = tc["function"]["name"]
                    try:
                        args = json.loads(tc["function"].get("arguments") or "{}")
                    except json.JSONDecodeError:
                        args = {}
                    self._log(f"Step {step}: {fn}({json.dumps(args)})")
                    res = self._exec(fn, args)
                    self._log(f"  -> {res}")
                    messages.append({"role": "tool", "tool_call_id": tc["id"], "content": res})
                # Keep only latest 2 image turns to bound token usage
                img_idxs = [i for i, m in enumerate(messages) if m["role"] == "user" and isinstance(m["content"], list)]
                for i in img_idxs[:-1]:
                    messages[i] = {"role": "user", "content": "[previous camera observation omitted]"}
                messages.append({"role": "user", "content": self._obs_parts(f"Observation after step {step}:")})
            self._log(f"Reached max steps ({max_steps}).")
        except Exception as e:
            self._log(f"Error: {e}")
        finally:
            with self.lock:
                try: self.base.stop()
                except Exception: pass
            with self._mu:
                self.running = False
