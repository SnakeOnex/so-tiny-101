#!/usr/bin/env python3
"""Minimal safe CLI harness, atomic pick/place macros & warm Unix-socket daemon for SO-101."""
import contextlib, io, json, math, os, shutil, signal, socket, subprocess, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from base import Base, WHEELS, drive_for, wheels_to_body
from camera import Camera
from control import move_to
from kinematics import ARM_JOINTS, fk, ik_check, pose, top_down
from so101 import SO101
from table import load_table, pixel_to_xy, table_path, xyz_to_pixel

TOP_CAM = os.environ.get("SO101_TOP_CAM", "HHWei")
WRIST_CAM = os.environ.get("SO101_WRIST_CAM", "Innomaker")
SOCK_PATH = os.environ.get("SO101_SOCK", "/tmp/so101/bot.sock")
HTTP_PORT = int(os.environ.get("SO101_HTTP_PORT", "8080"))
MAX_SPEED = float(os.environ.get("SO101_MAX_SPEED", "90.0"))
GRASP_OFFSET_Y = float(os.environ.get("SO101_GRASP_OFFSET_Y", "0.015"))  # grasp center is +15mm along tip +Y (yellow-jaw side)
Q_HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}
USAGE = (
    "Usage: bot.py [serve | stop | state | snap [DIR] | home [DUR] | relax | grip PCT [DUR] |\n"
    "               goto X Y Z [PITCH|-90|none] [YAW|none] [DUR] | delta DX DY DZ [DUR] |\n"
    "               pick X Y [Z] [YAW] | place X Y [Z] [YAW] |\n"
    "               base [stop] | drive VX VY OMEGA [SEC]]  (X Y may be px:U,V; --snap --no-snap --dir DIR)"
)


class BotError(Exception):
    pass


def _z_min(cal: dict | None) -> float:
    return float(os.environ["SO101_Z_MIN"]) if "SO101_Z_MIN" in os.environ else (round(cal["z_table"] - 0.005, 4) if cal else -0.028)


def _pop_flags(argv: list[str]) -> tuple[list[str], dict]:
    pos, fl, i = [], {"snap": None, "dir": "/tmp/so101"}, 0
    while i < len(argv):
        if argv[i] == "--snap": fl["snap"] = True
        elif argv[i] == "--no-snap": fl["snap"] = False
        elif argv[i] == "--dir" and i + 1 < len(argv): fl["dir"] = argv[i + 1]; i += 1
        else: pos.append(argv[i])
        i += 1
    return pos, fl


def _parse_xyz(args: list[str], cal: dict | None, z_default: float | None = None) -> tuple[float, float, float, list[str]]:
    """Parse `X Y [Z] ...` or `px:U,V [Z] ...`, projecting px at target Z (zero parallax with 3D P)."""
    is_px = bool(args and args[0].startswith("px:"))
    rest = args[1:] if is_px else args[2:]
    if not is_px and len(args) < 2:
        raise BotError(USAGE)
    if not rest:
        if z_default is None: raise BotError(USAGE)
        z = z_default
    elif rest[0].lower() == "auto" and z_default is not None:
        z, rest = z_default, rest[1:]
    else:
        z, rest = float(rest[0]), rest[1:]
    if is_px:
        if not cal: raise BotError(f"REFUSED: px:U,V requires {table_path()}. Run `python3 table.py calibrate`.")
        u, v = map(float, args[0][3:].split(","))
        x, y = pixel_to_xy(u, v, cal, z)
        print(f"Pixel:   px({u:.1f}, {v:.1f}) @ z={z:+.4f}m -> x={x:+.4f}m  y={y:+.4f}m")
        return x, y, z, rest
    return float(args[0]), float(args[1]), z, rest


def _print_state(arm: SO101, cal: dict | None = None) -> None:
    st = arm.state()
    q = {j: s["pos"] for j, s in st.items()}
    p, g = pose(q), st["gripper"]
    px = ""
    if cal:
        u, v = xyz_to_pixel(p["x"], p["y"], p["z"], cal)
        px = f"  px=({u:.0f},{v:.0f})  z_table={cal['z_table']:+.4f}m"
    print(f"Tip:     x={p['x']:+.4f}m ({p['x']*1000:+6.1f}mm)  y={p['y']:+.4f}m ({p['y']*1000:+6.1f}mm)  "
          f"z={p['z']:+.4f}m ({p['z']*1000:+6.1f}mm)  pitch={p['pitch']:+6.1f}°  roll={p['roll']:+6.1f}°{px}")
    print(f"Gripper: pos={g['pos']:5.1f}%  load={g['load']:+5.1f}%  (0%=closed, 100%=open)")
    print("Joints: ", "  ".join(f"{j}={q[j]:+6.1f}°" for j in ARM_JOINTS))


def _solve(target, q0, lim, pitches, yaw, z_min):
    if target[2] < z_min:
        raise BotError(f"REFUSED: z={target[2]:.4f}m is below desk safety floor Z_MIN={z_min:.4f}m")
    last = None
    for pitch in (pitches if isinstance(pitches, tuple) else (pitches,)):
        if yaw is not None and (pitch is None or abs(pitch + 90.0) < 1e-3):
            fn = lambda qi: top_down(*target, yaw=yaw, q_init=qi, limits=lim)
        elif yaw is not None:
            roll = ((math.degrees(math.atan2(-target[1], target[0] - 0.0388353)) + yaw + 180.0) % 360.0) - 180.0
            fn = lambda qi: ik_check(target, qi, pitch=pitch, roll=roll, limits=lim)
        else:
            fn = lambda qi: ik_check(target, qi, pitch=pitch, limits=lim)
        res = fn(q0)
        if not res["ok"]:
            alt = fn(None)
            if alt["ok"] or alt["pos_err_mm"] < res["pos_err_mm"]: res = alt
        if res["ok"]:
            return res["q"]
        last = res
    raise BotError(f"REFUSED: unreachable target {target} (pos_err={last['pos_err_mm']:.1f}mm, "
                   f"pitch_err={last['pitch_err_deg']}, clipped={last['clipped']})")


def _open_cams() -> dict[str, Camera]:
    cams = {}
    for name, dev in (("top", TOP_CAM), ("wrist", WRIST_CAM)):
        if not dev or dev.lower() == "none": continue
        try: cams[name] = Camera(dev, 640, 480)
        except Exception as e: print(f"[warn] camera {name} ({dev}) unavailable: {e}", file=sys.stderr)
    if cams:
        for c in cams.values(): c.latest()
        time.sleep(0.8)  # single cold auto-exposure warmup across open cameras
    return cams


def _draw_grid(path: str, w: int, h: int) -> None:
    """Overlay a subtle 50/100px coordinate ruler on top.jpg if ffmpeg is installed (SO101_GRID=0 disables)."""
    if os.environ.get("SO101_GRID") == "0" or not shutil.which("ffmpeg"):
        return
    vf = (
        "drawgrid=w=50:h=50:t=1:c=cyan@0.22,drawgrid=w=100:h=100:t=1:c=cyan@0.65,"
        + ",".join(f"drawtext=text='{x}':x={x+3}:y=4:fontsize=14:fontcolor=cyan:box=1:boxcolor=black@0.55" for x in range(100, w, 100))
        + "," + ",".join(f"drawtext=text='{y}':x=4:y={y+3}:fontsize=14:fontcolor=cyan:box=1:boxcolor=black@0.55" for y in range(100, h, 100))
    )
    tmp = f"{path}.grid.jpg"
    r = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", path, "-vf", vf, tmp], capture_output=True)
    if r.returncode == 0 and os.path.isfile(tmp):
        os.replace(tmp, path)


def _snap(out_dir: str = "/tmp/so101", cams: dict[str, Camera] | None = None, settle: float = 0.0) -> None:
    os.makedirs(out_dir, exist_ok=True)
    if settle > 0: time.sleep(settle)
    active = _open_cams() if cams is None else cams
    if not active: raise BotError("No cameras available for snap.")
    try:
        for name, cam in active.items():
            path = os.path.join(out_dir, f"{name}.jpg")
            data = cam.snap()
            with open(path, "wb") as f: f.write(data)
            if name == "top": _draw_grid(path, cam.width, cam.height)
            print(f"{name:<5} {path} ({cam.width}x{cam.height}, {os.path.getsize(path)/1024:.1f} KB)")
    finally:
        if cams is None:
            for c in active.values(): c.close()


def _wait_gripper(arm: SO101, timeout: float = 0.6) -> dict:
    t0, g = time.monotonic(), (time.sleep(0.15), arm.state(["gripper"])["gripper"])[1]
    while time.monotonic() - t0 < timeout:
        time.sleep(0.08)
        g2 = arm.state(["gripper"])["gripper"]
        if abs(g2["pos"] - g["pos"]) < 0.8: return g2
        g = g2
    return g


def _tip_for_grasp(x: float, y: float, z: float, q_ref, lim, pitches, yaw, z_min) -> tuple[float, float, float]:
    """Shift grasp-center (x, y) -> static blue-jaw tip along local +Y (keeps table.json valid)."""
    if abs(GRASP_OFFSET_Y) < 1e-6: return x, y, z
    _, R = fk(_solve((x, y, z), q_ref, lim, pitches, yaw, z_min))
    return x - GRASP_OFFSET_Y * R[0][1], y - GRASP_OFFSET_Y * R[1][1], z


def _pick_or_place(arm: SO101, kind: str, x: float, y: float, z: float, yaw: float | None, z_min: float) -> None:
    q0, lim = arm.read(), arm.limits()
    p0 = pose(q0)
    z_hi = min(0.075, max(z + 0.055, 0.055)) if kind == "pick" else max(z + 0.055, 0.085)
    z_end = max(z_hi, 0.090) if kind == "pick" else z_hi
    p_all, p_work = (-90.0, -75.0, -60.0, None), ((-90.0,) if kind == "pick" else (-90.0, -75.0, -60.0))
    tx, ty, tz = _tip_for_grasp(x, y, z, q0, lim, p_work, yaw, z_min)

    # Pre-validate every waypoint with IK before moving
    q_tr = (_solve((p0["x"], p0["y"], z_hi), q0, lim, p_all, None, z_min)
            if p0["z"] < z_hi - 0.015 and math.hypot(tx - p0["x"], ty - p0["y"]) > 0.02 else None)
    q_app = _solve((tx, ty, z_hi), q_tr or q0, lim, p_all, yaw, z_min)
    q_work = _solve((tx, ty, tz), q_app, lim, p_work, yaw, z_min)
    q_end = _solve((tx, ty, z_end), q_work, lim, p_all, yaw, z_min)

    if kind == "pick": move_to(arm, {"gripper": 100.0}, duration=0.6, max_speed=150.0)
    if q_tr is not None: move_to(arm, q_tr, duration=0.8, max_speed=MAX_SPEED)
    move_to(arm, q_app, duration=1.3, max_speed=MAX_SPEED)
    move_to(arm, q_work, duration=1.0, max_speed=MAX_SPEED)
    move_to(arm, {"gripper": 0.0 if kind == "pick" else 80.0}, duration=0.8, max_speed=150.0)
    g = _wait_gripper(arm)
    if kind == "pick":
        ok = (g["pos"] >= 5.0) or (abs(g["load"]) >= 10.0)
        print(f"Grasp:   {'HELD' if ok else 'LIKELY_MISSED (check wrist.jpg)'}  pos={g['pos']:5.1f}%  load={g['load']:+5.1f}%")
    move_to(arm, q_end, duration=1.1, max_speed=MAX_SPEED)


def _dispatch(argv: list[str], arm: SO101 | None = None, cams: dict[str, Camera] | None = None) -> None:
    pos, fl = _pop_flags(argv)
    cmd, *args = pos or ["state"]
    cal = load_table()
    z_min = _z_min(cal)
    if cmd == "snap":
        _snap(args[0] if args else fl["dir"], cams=cams)
        return

    moved, default_snap = False, False
    with (contextlib.nullcontext(arm) if arm is not None else SO101()) as a:
        if cmd == "state":
            _print_state(a, cal)
        elif cmd == "home":
            move_to(a, Q_HOME, duration=float(args[0]) if args else 2.0, max_speed=MAX_SPEED)
            _print_state(a, cal); moved = True
        elif cmd == "relax":
            a.torque(False)
            with Base(a) as b:
                if b.present():
                    b.stop(release=True)
            print("Torque OFF")
        elif cmd == "base":
            with Base(a) as b:
                if not b.present():
                    raise BotError("REFUSED: base wheels (IDs 7/8/9) not responding on bus.")
                if args and args[0] == "stop":
                    b.stop(release=True); print("Base stopped (torque OFF).")
                else:
                    st = b.state()
                    for name, s in st.items():
                        print(f"{name:<17} vel={s['vel']:+6d}  load={s['load']:+5.1f}%  {s['volt']:4.1f}V  {s['temp']:2d}C")
                    vx, vy, om = wheels_to_body(*(st[w]["vel"] for w in WHEELS), b.wheel_radius, b.base_radius)
                    print(f"Body:             vx={vx:+.3f} m/s  vy={vy:+.3f} m/s  omega={om:+.1f} deg/s")
        elif cmd == "drive" and len(args) >= 3:
            vx, vy, om = map(float, args[:3])
            dur = float(args[3]) if len(args) >= 4 else 1.0
            if max(abs(vx), abs(vy)) > 0.4 or abs(om) > 90.0 or not (0.0 < dur <= 10.0):
                raise BotError("REFUSED: drive bounds are |vx|,|vy|<=0.4 m/s, |omega|<=90 deg/s, 0<sec<=10.")
            with Base(a) as b:
                if not b.present():
                    raise BotError("REFUSED: base wheels (IDs 7/8/9) not responding on bus.")
                drive_for(b, vx, vy, om, dur)
            print(f"Drove:   vx={vx:+.2f} m/s  vy={vy:+.2f} m/s  omega={om:+.1f} deg/s  for {dur:.2f}s")
            moved = True
        elif cmd == "grip" and args:
            move_to(a, {"gripper": max(0.0, min(100.0, float(args[0])))}, duration=float(args[1]) if len(args) >= 2 else 0.8, max_speed=150.0)
            _wait_gripper(a)
            _print_state(a, cal); moved = True
        elif cmd == "goto" and args:
            x, y, z, rest = _parse_xyz(args, cal)
            pitch = None if (rest and rest[0].lower() == "none") else (float(rest[0]) if rest else -90.0)
            yaw = None if (len(rest) < 2 or rest[1].lower() == "none") else float(rest[1])
            dur = float(rest[2]) if len(rest) >= 3 else 2.0
            move_to(a, _solve((x, y, z), a.read(), a.limits(), pitch, yaw, z_min), duration=dur, max_speed=MAX_SPEED)
            _print_state(a, cal); moved = True
        elif cmd == "delta" and len(args) >= 3:
            dx, dy, dz = map(float, args[:3])
            q0, lim = a.read(), a.limits()
            p = pose(q0)
            move_to(a, _solve((p["x"]+dx, p["y"]+dy, p["z"]+dz), q0, lim, (p["pitch"], -75.0, -60.0, None), None, z_min),
                    duration=float(args[3]) if len(args) >= 4 else 1.2, max_speed=MAX_SPEED)
            _print_state(a, cal); moved = True
        elif cmd in ("pick", "place") and args:
            z_def = (cal["z_table"] if cal else -0.025) + (0.015 if cmd == "pick" else 0.020)
            x, y, z, rest = _parse_xyz(args, cal, z_default=z_def)
            yaw = None if (not rest or rest[0].lower() == "none") else float(rest[0])
            _pick_or_place(a, cmd, x, y, z, yaw, z_min)
            _print_state(a, cal); moved = True; default_snap = True
        else:
            raise BotError(USAGE)

    if default_snap if fl["snap"] is None else fl["snap"]:
        _snap(fl["dir"], cams=cams, settle=(0.05 if moved else 0.0))


def _rpc(argv: list[str], sock_path: str = SOCK_PATH) -> tuple[int, str] | None:
    if os.environ.get("SO101_DIRECT") == "1" or not os.path.exists(sock_path):
        return None
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
            s.connect(sock_path)
            s.sendall((json.dumps(argv) + "\n").encode())
            buf = bytearray()
            while (chunk := s.recv(65536)): buf.extend(chunk)
        r = json.loads(buf.decode())
        return int(r.get("rc", 0)), str(r.get("out", ""))
    except (FileNotFoundError, ConnectionRefusedError):
        return None


def _start_mjpeg(cams: dict[str, Camera], port: int) -> ThreadingHTTPServer | None:
    if not cams or port <= 0:
        return None
    class _H(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
        def do_GET(self):
            p = self.path.split("?", 1)[0].strip("/")
            if not p:
                imgs = "".join(f'<div><h3>{n}</h3><img src="/{n}.mjpg" style="max-width:100%"></div>' for n in cams)
                body = f'<!doctype html><body style="margin:8px;background:#111;color:#eee;font-family:sans-serif;display:flex;gap:12px;flex-wrap:wrap">{imgs}</body>'.encode()
                self.send_response(200); self.send_header("Content-Type", "text/html"); self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
            elif p.endswith(".jpg") and (c := cams.get(p[:-4])):
                jpg = c.snap()
                self.send_response(200); self.send_header("Content-Type", "image/jpeg"); self.send_header("Content-Length", str(len(jpg))); self.end_headers(); self.wfile.write(jpg)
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
    class _S(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True
    httpd = _S(("0.0.0.0", port), _H)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


def _serve(sock_path: str = SOCK_PATH) -> None:
    if os.path.exists(sock_path):
        if _rpc(["state"], sock_path) is not None: sys.exit(f"Daemon already running on {sock_path}")
        os.unlink(sock_path)
    os.makedirs(os.path.dirname(sock_path), exist_ok=True)
    stop = False
    def _sig(*_):
        nonlocal stop; stop = True
    signal.signal(signal.SIGINT, _sig); signal.signal(signal.SIGTERM, _sig)

    with SO101() as arm:
        cams = _open_cams()
        httpd = _start_mjpeg(cams, HTTP_PORT)
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(sock_path); srv.listen(8); srv.settimeout(0.25)
        mjpeg_info = f", mjpeg=:{HTTP_PORT}" if httpd else ""
        print(f"bot daemon ready on {sock_path}  (arm=open, cams={list(cams)}{mjpeg_info})", flush=True)
        try:
            while not stop:
                try: conn, _ = srv.accept()
                except socket.timeout: continue
                with conn:
                    raw = conn.makefile("r", encoding="utf-8").readline()
                    if not raw: continue
                    argv = json.loads(raw)
                    if argv and argv[0] == "stop":
                        conn.sendall((json.dumps({"rc": 0, "out": "Daemon stopping.\n"}) + "\n").encode())
                        stop = True; continue
                    buf, rc = io.StringIO(), 0
                    try:
                        with contextlib.redirect_stdout(buf): _dispatch(argv, arm=arm, cams=cams)
                    except Exception as e:
                        rc = 1; buf.write(f"{e}\n")
                    conn.sendall((json.dumps({"rc": rc, "out": buf.getvalue()}) + "\n").encode())
        finally:
            srv.close()
            if os.path.exists(sock_path): os.unlink(sock_path)
            for c in cams.values(): c.close()
            if httpd:
                httpd.shutdown(); httpd.server_close()
            print("bot daemon stopped.", flush=True)


def main() -> None:
    argv = sys.argv[1:] or ["state"]
    if argv[0] == "serve": _serve(); return
    if argv[0] == "stop":
        res = _rpc(["stop"])
        if res is None: print("Daemon not running."); return
        print(res[1], end=""); sys.exit(res[0])
    if (res := _rpc(argv)) is not None:
        (sys.stdout if res[0] == 0 else sys.stderr).write(res[1]); sys.exit(res[0])
    try: _dispatch(argv)
    except (BotError, RuntimeError) as e: sys.exit(str(e))


if __name__ == "__main__":
    main()
