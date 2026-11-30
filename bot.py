#!/usr/bin/env python3
"""Minimal safe CLI harness for agent control of the SO-101 + dual cameras (uncalibrated RGB-only)."""
import os, sys, time
from camera import Camera
from control import move_to
from kinematics import ARM_JOINTS, ik_check, pose, top_down
from so101 import SO101

TOP_CAM = os.environ.get("SO101_TOP_CAM", "HHWei")
WRIST_CAM = os.environ.get("SO101_WRIST_CAM", "Innomaker")
Z_MIN = float(os.environ.get("SO101_Z_MIN", "-0.028"))  # calibrated desk floor (meters)
MAX_SPEED = float(os.environ.get("SO101_MAX_SPEED", "90.0"))
Q_HOME = {"shoulder_pan": 0.0, "shoulder_lift": -35.0, "elbow_flex": 25.0, "wrist_flex": 70.0, "wrist_roll": 0.0}


def _print_state(arm: SO101) -> None:
    st = arm.state()
    q = {j: s["pos"] for j, s in st.items()}
    p, g = pose(q), st["gripper"]
    print(f"Tip:     x={p['x']:+.4f}m ({p['x']*1000:+6.1f}mm)  y={p['y']:+.4f}m ({p['y']*1000:+6.1f}mm)  "
          f"z={p['z']:+.4f}m ({p['z']*1000:+6.1f}mm)  pitch={p['pitch']:+6.1f}°  roll={p['roll']:+6.1f}°")
    print(f"Gripper: pos={g['pos']:5.1f}%  load={g['load']:+5.1f}%  (0%=closed, 100%=open)")
    print("Joints: ", "  ".join(f"{j}={q[j]:+6.1f}°" for j in ARM_JOINTS))


def _solve_checked(target, q0, lim, pitch, yaw):
    if target[2] < Z_MIN:
        sys.exit(f"REFUSED: z={target[2]:.4f}m is below desk safety floor Z_MIN={Z_MIN:.4f}m")
    fn = (lambda qi: top_down(*target, yaw=yaw, q_init=qi, limits=lim)) if yaw is not None else (
         lambda qi: ik_check(target, qi, pitch=pitch, limits=lim))
    res = fn(q0)
    if not res["ok"]:
        alt = fn(None)
        if alt["ok"] or alt["pos_err_mm"] < res["pos_err_mm"]:
            res = alt
    if not res["ok"]:
        sys.exit(f"REFUSED: unreachable target {target} (pos_err={res['pos_err_mm']:.1f}mm, "
                 f"pitch_err={res['pitch_err_deg']}, clipped={res['clipped']})")
    return res


def _snap(out_dir: str = "/tmp/so101") -> None:
    os.makedirs(out_dir, exist_ok=True)
    with Camera(TOP_CAM, 640, 480) as top, Camera(WRIST_CAM, 640, 480) as wrist:
        top.latest(); wrist.latest()
        time.sleep(0.8)  # let cold auto-exposure settle on both cameras in parallel
        for name, cam in (("top", top), ("wrist", wrist)):
            path = os.path.join(out_dir, f"{name}.jpg")
            data = cam.snap()
            with open(path, "wb") as f:
                f.write(data)
            print(f"{name:<5} {path} ({cam.width}x{cam.height}, {len(data)/1024:.1f} KB)")


def main() -> None:
    cmd, *args = sys.argv[1:] or ["state"]
    if cmd == "snap":
        _snap(args[0] if args else "/tmp/so101")
        return
    with SO101() as arm:
        if cmd == "state":
            _print_state(arm)
        elif cmd == "home":
            dur = float(args[0]) if args else 2.0
            move_to(arm, Q_HOME, duration=dur, max_speed=MAX_SPEED)
            _print_state(arm)
        elif cmd == "relax":
            arm.torque(False)
            print("Torque OFF")
        elif cmd == "grip" and args:
            pct, dur = max(0.0, min(100.0, float(args[0]))), (float(args[1]) if len(args) >= 2 else 0.8)
            move_to(arm, {"gripper": pct}, duration=dur, max_speed=150.0)
            _print_state(arm)
        elif cmd == "goto" and len(args) >= 3:
            x, y, z = map(float, args[:3])
            pitch = None if (len(args) >= 4 and args[3].lower() == "none") else (float(args[3]) if len(args) >= 4 else -90.0)
            yaw = None if (len(args) < 5 or args[4].lower() == "none") else float(args[4])
            dur = float(args[5]) if len(args) >= 6 else 2.0
            q0, lim = arm.read(), arm.limits()
            res = _solve_checked((x, y, z), q0, lim, pitch, yaw)
            move_to(arm, res["q"], duration=dur, max_speed=MAX_SPEED)
            _print_state(arm)
        elif cmd == "delta" and len(args) >= 3:
            dx, dy, dz = map(float, args[:3])
            dur = float(args[3]) if len(args) >= 4 else 1.2
            q0, lim = arm.read(), arm.limits()
            p = pose(q0)
            res = _solve_checked((p["x"] + dx, p["y"] + dy, p["z"] + dz), q0, lim, p["pitch"], None)
            move_to(arm, res["q"], duration=dur, max_speed=MAX_SPEED)
            _print_state(arm)
        else:
            sys.exit(
                "Usage: bot.py [state | snap [DIR] | home [DUR] | relax | grip PCT [DUR] |\n"
                "               goto X Y Z [PITCH|-90|none] [YAW|none] [DUR] | delta DX DY DZ [DUR]]"
            )


if __name__ == "__main__":
    main()
