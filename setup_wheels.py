#!/usr/bin/env python3
"""Minimal LeKiwi wheel ID (7/8/9) & velocity-mode setup helper."""
import os, sys, time
from so101 import _open_serial, _txrx, resolve_port

WHEELS = {"left": 7, "back": 8, "right": 9, "7": 7, "8": 8, "9": 9}
NAMES = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex",
         5: "wrist_roll", 6: "gripper", 7: "base_left_wheel", 8: "base_back_wheel", 9: "base_right_wheel"}
MODES = {0: "POS", 1: "VEL", 2: "PWM", 3: "STEP"}

def rd(fd: int, mid: int, reg: int, n: int = 1) -> bytes:
    return _txrx(fd, mid, 0x02, bytes([reg, n]), expect=n)

def wr(fd: int, mid: int, reg: int, data: bytes) -> None:
    _txrx(fd, mid, 0x03, bytes([reg]) + data)

def ping(fd: int, mid: int, timeout: float = 0.015) -> bool:
    try: _txrx(fd, mid, 0x01, timeout=timeout); return True
    except TimeoutError: return False

def scan(fd: int) -> list[int]:
    return [i for i in range(1, 21) if ping(fd, i)]

def vel_bytes(speed: int) -> bytes:
    mag = min(abs(speed), 0x7FFF)
    return (mag | 0x8000 if speed < 0 else mag).to_bytes(2, "little")

def main() -> None:
    cmd, *args = sys.argv[1:] or ["scan"]
    fd = _open_serial(resolve_port(os.environ.get("SO101_PORT")))
    try:
        if cmd == "scan":
            for i in scan(fd) or print("No servos found (IDs 1..20).") or []:
                m, t = rd(fd, i, 33)[0], rd(fd, i, 56, 8)
                print(f"ID {i:2d}  {NAMES.get(i, '?'):<16}  {MODES.get(m, m):<4}  {t[6]/10:4.1f}V  {t[7]:2d}C")
        elif cmd == "set" and len(args) == 1 and args[0] in WHEELS:
            new_id, found = WHEELS[args[0]], scan(fd)
            if len(found) != 1:
                sys.exit(f"Expected exactly 1 servo, found {found}. Connect ONLY one wheel.")
            old_id = found[0]
            wr(fd, old_id, 40, b"\x00"); wr(fd, old_id, 55, b"\x00")
            if old_id != new_id:
                try: wr(fd, old_id, 5, bytes([new_id]))
                except TimeoutError: pass
                time.sleep(0.05)
                if not ping(fd, new_id, 0.05): sys.exit(f"No reply at new ID {new_id}")
            wr(fd, new_id, 7, b"\x00"); wr(fd, new_id, 33, b"\x01"); wr(fd, new_id, 55, b"\x01")
            print(f"OK: ID {old_id} -> {new_id} ({NAMES[new_id]}, {MODES[rd(fd, new_id, 33)[0]]})")
        elif cmd == "spin":
            who = args[0] if args else "all"
            speed = int(args[1]) if len(args) > 1 else 400
            sec = float(args[2]) if len(args) > 2 else 0.8
            mids = [7, 8, 9] if who == "all" else [WHEELS.get(who, int(who))]
            for i in mids:
                if not ping(fd, i, 0.05) or rd(fd, i, 33)[0] != 1:
                    sys.exit(f"ID {i} missing or not in VEL mode")
            try:
                for i in mids:
                    print(f"Spinning ID {i} ({NAMES.get(i, '?')}) ±{speed}...")
                    wr(fd, i, 40, b"\x01")
                    for v in (speed, 0, -speed, 0):
                        wr(fd, i, 46, vel_bytes(v)); time.sleep(sec if v else 0.2)
                    wr(fd, i, 40, b"\x00")
            finally:
                for i in mids:
                    try: wr(fd, i, 46, b"\x00\x00"); wr(fd, i, 40, b"\x00")
                    except Exception: pass
        else:
            sys.exit("Usage: [SO101_PORT=...] setup_wheels.py [scan | set left|back|right | spin [left|back|right|all] [speed] [sec]]")
    finally:
        os.close(fd)

if __name__ == "__main__":
    main()
