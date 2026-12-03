#!/usr/bin/env python3
"""Zero-dependency camera <-> tabletop calibration (table.json): 2D homography H or 3D P = K[R|t].

Usage:
  table.py calibrate [--flat] [X0 X1 Y0 Y1]  # hands-free 8-pose 3D (or 4-pose flat) dance + click tip
  table.py fit u1,v1 ...             # fit from saved poses or explicit u,v=x,y[,z] pairs
  table.py info                      # print calibration summary & reference grid
  table.py px2xy U V [Z]             # overhead pixel (u, v) -> robot (x, y) at height Z
  table.py xy2px X Y [Z]             # robot (x, y, Z) -> overhead pixel (u, v)
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
import json, math, os, sys, threading, time
from kinematics import _solve

DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "table.json")
POSES_PATH = "/tmp/so101/calib_poses.json"
Q_HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}
CALIB_BOX = (0.20, 0.28, 0.05, 0.15)  # (x0, x1, y0, y1) m — left (+Y) & clear for pitch=-45°


def _mm(A, B):
    return [[sum(A[r][k] * B[k][c] for k in range(len(B))) for c in range(len(B[0]))] for r in range(len(A))]


def _norm(pts):
    """Isotropic Hartley normalization for 2D or 3D points."""
    n, d = len(pts), len(pts[0])
    m = [sum(p[k] for p in pts) / n for k in range(d)]
    rad = sum(math.sqrt(sum((p[k] - m[k]) ** 2 for k in range(d))) for p in pts) / n
    s = math.sqrt(d) / max(rad, 1e-12)
    T = [[s if r == c else (-s * m[r] if c == d else 0.0) for c in range(d + 1)] for r in range(d)] + [[0.0] * d + [1.0]]
    return [tuple((p[k] - m[k]) * s for k in range(d)) for p in pts], T


def invert_3x3(M):
    (a, b, c), (d, e, f), (g, h, i) = M
    C = [[e*i - f*h, c*h - b*i, b*f - c*e], [f*g - d*i, a*i - c*g, c*d - a*f], [d*h - e*g, b*g - a*h, a*e - b*d]]
    det = a * C[0][0] + b * C[1][0] + c * C[2][0]
    if abs(det) < 1e-15:
        raise ValueError("Singular 3x3 matrix (points may be collinear)")
    return [[v / det for v in row] for row in C]


def apply_h(H, x: float, y: float) -> tuple[float, float]:
    w = H[2][0] * x + H[2][1] * y + H[2][2]
    return (H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w


def _dlt(rows, rhs):
    m = len(rows[0])
    AtA = [[sum(r[i] * r[j] for r in rows) for j in range(m)] for i in range(m)]
    Atb = [sum(r[i] * b for r, b in zip(rows, rhs)) for i in range(m)]
    return _solve(AtA, Atb)


def solve_homography(src, dst):
    """3x3 homography src -> dst (>=4 pairs) via Hartley-normalized DLT."""
    sn, Ts = _norm(src)
    dn, Td = _norm(dst)
    rows, rhs = [], []
    for (u, v), (x, y) in zip(sn, dn):
        rows.append([u, v, 1.0, 0.0, 0.0, 0.0, -x * u, -x * v]); rhs.append(x)
        rows.append([0.0, 0.0, 0.0, u, v, 1.0, -y * u, -y * v]); rhs.append(y)
    h = _dlt(rows, rhs)
    H = _mm(invert_3x3(Td), _mm([[h[0], h[1], h[2]], [h[3], h[4], h[5]], [h[6], h[7], 1.0]], Ts))
    s = H[2][2] if abs(H[2][2]) > 1e-12 else 1.0
    return [[v / s for v in row] for row in H]


def solve_proj(pts3d, pts2d):
    """3x4 camera projection P = K[R|t] mapping (x, y, z) -> (u, v) (>=6 non-coplanar pairs)."""
    wn, Tw = _norm(pts3d)
    in_, Ti = _norm(pts2d)
    rows, rhs = [], []
    for (x, y, z), (u, v) in zip(wn, in_):
        rows.append([x, y, z, 1.0, 0.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u * z]); rhs.append(u)
        rows.append([0.0, 0.0, 0.0, 0.0, x, y, z, 1.0, -v * x, -v * y, -v * z]); rhs.append(v)
    p = _dlt(rows, rhs)
    P = _mm(invert_3x3(Ti), _mm([p[0:4], p[4:8], [*p[8:11], 1.0]], Tw))
    s = math.sqrt(sum(v * v for v in P[2][:3])) or 1.0
    return [[v / s for v in row] for row in P]


def table_path(path: str | None = None) -> str:
    return path or os.environ.get("SO101_TABLE") or DEFAULT_PATH


def load_table(path: str | None = None) -> dict | None:
    p = table_path(path)
    return json.load(open(p)) if os.path.isfile(p) else None


def save_table(cal: dict, path: str | None = None) -> str:
    p = table_path(path)
    with open(p, "w") as f:
        json.dump(cal, f, indent=2)
    return p


def _slice_h(P, z: float):
    """Exact 3x3 plane-to-image homography for horizontal plane at height z."""
    return [[r[0], r[1], r[2] * z + r[3]] for r in P]


def pixel_to_xy(u: float, v: float, cal: dict, z: float | None = None) -> tuple[float, float]:
    """Map overhead pixel (u, v) -> robot (x, y) at height z (defaults to z_table; zero parallax for 3D P)."""
    if "P" in cal:
        return apply_h(invert_3x3(_slice_h(cal["P"], cal["z_table"] if z is None else z)), u, v)
    return apply_h(cal["H"], u, v)


def xyz_to_pixel(x: float, y: float, z: float | None, cal: dict) -> tuple[float, float]:
    """Project robot (x, y, z) -> overhead pixel (u, v)."""
    if "P" in cal:
        zz = cal["z_table"] if z is None else z
        P = cal["P"]
        w = P[2][0] * x + P[2][1] * y + P[2][2] * zz + P[2][3]
        return (P[0][0]*x + P[0][1]*y + P[0][2]*zz + P[0][3]) / w, (P[1][0]*x + P[1][1]*y + P[1][2]*zz + P[1][3]) / w
    return apply_h(cal["H_inv"], x, y)


def fit_table(points: list[dict], z_table: float | None = None) -> dict:
    """Fit 3D P = K[R|t] (if >=6 points spanning z) or 2D homography H (if coplanar >=4 points)."""
    zs = [p["z"] for p in points if p.get("z") is not None]
    is_3d = len(points) >= 6 and len(zs) == len(points) and (max(zs) - min(zs)) > 0.015
    zt = z_table if z_table is not None else (float(os.environ.get("SO101_Z_TABLE", "-0.025")) if (is_3d or not zs) else sum(zs) / len(zs))
    cal: dict = {"model": "3d" if is_3d else "2d", "z_table": round(zt, 5), "points": points}
    if is_3d:
        cal["P"] = solve_proj([(p["x"], p["y"], p["z"]) for p in points], [(p["u"], p["v"]) for p in points])
    else:
        H = solve_homography([(p["u"], p["v"]) for p in points], [(p["x"], p["y"]) for p in points])
        cal["H"], cal["H_inv"] = H, invert_3x3(H)
    errs_mm = [math.hypot(*(a - b for a, b in zip(pixel_to_xy(p["u"], p["v"], cal, p.get("z")), (p["x"], p["y"])))) * 1000 for p in points]
    errs_px = [math.hypot(*(a - b for a, b in zip(xyz_to_pixel(p["x"], p["y"], p.get("z"), cal), (p["u"], p["v"])))) for p in points]
    cal["reproj_err_mm"], cal["reproj_err_px"] = round(max(errs_mm), 3), round(max(errs_px), 3)
    return cal


def _click_images(imgs: list[str]) -> list[tuple[float, float]]:
    """Minimal stdlib web clicker: 1 click on the closed gripper tip per calibration photo."""
    data = [open(p, "rb").read() for p in imgs]
    n = len(imgs)
    html = f"""<!doctype html><body style="font:14px monospace;background:#111;color:#eee;margin:16px">
<div id=s></div><img id=im style="display:block;margin:8px 0;cursor:crosshair"><button onclick="pts.pop();show()">Undo</button>
<script>const N={n},pts=[],im=document.getElementById('im');
function show(){{if(pts.length===N){{fetch('/d',{{method:'POST',body:JSON.stringify(pts)}});
  document.getElementById('s').textContent='Done! You can close this tab.';im.style.opacity=.3;return;}}
  document.getElementById('s').textContent=`Click closed gripper tip (${{pts.length+1}}/${{N}})`;im.src='/i/'+pts.length;}}
im.onclick=e=>{{if(pts.length>=N)return;const r=im.getBoundingClientRect();
  pts.push([(e.clientX-r.left)*im.naturalWidth/r.width,(e.clientY-r.top)*im.naturalHeight/r.height]);show();}};show();
</script></body>""".encode()
    out, done = [], threading.Event()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
        def do_GET(self):
            body, ct = (data[int(self.path[3:])], "image/jpeg") if self.path.startswith("/i/") else (html, "text/html")
            self.send_response(200); self.send_header("Content-Type", ct); self.end_headers(); self.wfile.write(body)
        def do_POST(self):
            out.extend((float(u), float(v)) for u, v in json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
            self.send_response(200); self.end_headers(); self.wfile.write(b"ok"); done.set()

    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Open http://127.0.0.1:{srv.server_address[1]}/ and click the closed gripper tip in each photo ({n} clicks).", flush=True)
    try:
        while not done.is_set(): done.wait(0.2)
    finally:
        srv.shutdown(); srv.server_close()
    return out


def _calibrate(flat: bool = False, box: tuple[float, float, float, float] = CALIB_BOX) -> None:
    from camera import Camera
    from control import move_to
    from kinematics import ik_check, pose
    from so101 import SO101

    if os.path.exists(os.environ.get("SO101_SOCK", "/tmp/so101/bot.sock")):
        sys.exit("Stop the bot daemon first (`python3 bot.py stop`) so calibrate can open the arm & camera.")
    os.makedirs(os.path.dirname(POSES_PATH), exist_ok=True)
    x0, x1, y0, y1 = box
    xy = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    zs = (-0.010,) if flat else (-0.010, 0.070)
    targets = [(x, y, z) for z in zs for (x, y) in xy]
    poses, imgs = [], []

    with SO101() as arm, Camera(os.environ.get("SO101_TOP_CAM", "HHWei"), 640, 480) as cam:
        cam.latest(); time.sleep(0.8)
        lim = arm.limits()
        move_to(arm, {"gripper": 0.0}, duration=0.8, max_speed=150.0)
        q = arm.read()
        for i, tgt in enumerate(targets):
            res = ik_check(tgt, q, pitch=-45.0, limits=lim)
            if not res["ok"]: res = ik_check(tgt, None, pitch=-45.0, limits=lim)
            move_to(arm, res["q"], duration=1.5, max_speed=90.0)
            time.sleep(0.25)
            q = arm.read()
            p = pose(q)
            img = f"/tmp/so101/calib_{i}.jpg"
            with open(img, "wb") as f: f.write(cam.snap())
            poses.append({"x": p["x"], "y": p["y"], "z": p["z"], "img": img})
            imgs.append(img)
            print(f"[{i+1}/{len(targets)}] x={p['x']:+.4f}m  y={p['y']:+.4f}m  z={p['z']:+.4f}m -> {img}", flush=True)
        move_to(arm, Q_HOME, duration=1.5, max_speed=90.0)

    with open(POSES_PATH, "w") as f: json.dump(poses, f, indent=2)
    pixels = _click_images(imgs)
    z_table = float(os.environ.get("SO101_Z_TABLE", "-0.025"))
    cal = fit_table([{**p, "u": u, "v": v} for p, (u, v) in zip(poses, pixels)], z_table=z_table)
    print(f"Saved {save_table(cal)}")
    _print_info(cal)


def _print_info(cal: dict) -> None:
    zt = cal["z_table"]
    pts = cal["points"]
    cx = sum(p["x"] for p in pts) / len(pts)
    cy = sum(p["y"] for p in pts) / len(pts)
    u0, v0 = xyz_to_pixel(cx, cy, zt, cal)
    ux, vx = xyz_to_pixel(cx + 0.01, cy, zt, cal)
    uy, vy = xyz_to_pixel(cx, cy + 0.01, zt, cal)
    print(f"Table [{cal['model'].upper()}, {len(pts)} pts]: z_table={zt:+.4f}m  "
          f"max_err={cal['reproj_err_mm']:.2f}mm ({cal['reproj_err_px']:.2f}px)")
    print(f"Axes at ({cx:+.2f}, {cy:+.2f}): +1cm X=({ux-u0:+.1f},{vx-v0:+.1f})px  +1cm Y=({uy-u0:+.1f},{vy-v0:+.1f})px")
    ys = (round(cy - 0.06, 2), round(cy, 2), round(cy + 0.06, 2))
    for x in (0.14, 0.18, 0.22, 0.26):
        print("  " + "   ".join(f"({x:.2f},{y:+.2f})->({xyz_to_pixel(x, y, zt, cal)[0]:5.0f},{xyz_to_pixel(x, y, zt, cal)[1]:4.0f})"
                                for y in ys))


def main() -> None:
    cmd, *args = sys.argv[1:] or ["info"]
    if cmd == "calibrate":
        flat = "--flat" in args
        nums = [float(a) for a in args if a != "--flat"]
        box = tuple(nums) if len(nums) == 4 else CALIB_BOX
        _calibrate(flat=flat, box=box)
    elif cmd == "fit" and len(args) >= 4:
        if "=" in args[0]:
            pts = []
            for a in args:
                u, v = map(float, a.split("=")[0].split(","))
                xyz = list(map(float, a.split("=")[1].split(",")))
                pts.append({"u": u, "v": v, "x": xyz[0], "y": xyz[1], **({"z": xyz[2]} if len(xyz) >= 3 else {})})
        else:
            poses = json.load(open(POSES_PATH))
            pts = [{**p, "u": u, "v": v} for p, (u, v) in zip(poses, (tuple(map(float, a.split(","))) for a in args))]
        cal = fit_table(pts)
        print(f"Saved {save_table(cal)}")
        _print_info(cal)
    elif cmd == "info":
        cal = load_table() or sys.exit(f"No calibration at {table_path()}. Run `python3 table.py calibrate`.")
        _print_info(cal)
    elif cmd in ("px2xy", "xy2px") and len(args) in (2, 3):
        cal = load_table() or sys.exit(f"No calibration at {table_path()}. Run `python3 table.py calibrate`.")
        a, b = float(args[0]), float(args[1])
        z = float(args[2]) if len(args) == 3 else cal["z_table"]
        if cmd == "px2xy":
            x, y = pixel_to_xy(a, b, cal, z)
            print(f"px({a:.1f}, {b:.1f}) @ z={z:+.4f}m -> x={x:+.4f}m ({x*1000:+6.1f}mm)  y={y:+.4f}m ({y*1000:+6.1f}mm)")
        else:
            u, v = xyz_to_pixel(a, b, z, cal)
            print(f"xyz({a:+.4f}, {b:+.4f}, {z:+.4f})m -> px({u:.1f}, {v:.1f})")
    else:
        sys.exit(__doc__.strip())


if __name__ == "__main__":
    main()
