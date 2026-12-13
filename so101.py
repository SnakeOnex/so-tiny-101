#!/usr/bin/env python3
"""Minimal zero-dependency SO-101 library & CLI (termios + calibration + clamping)."""
import glob, json, os, select, sys, termios, time

CALIB_CANDIDATES = (
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json"),
    os.path.expanduser("~/fun/lerobot/calibration/robots/so101_follower/my_awesome_follower_arm.json"),
)
STEPS_PER_DEG = 4096 / 360.0
TORQUE_EN, GOAL_POS, PRESENT_POS = 40, 42, 56


def _find_calib(path: str | None) -> str:
    for p in (path, os.environ.get("SO101_CALIB"), *CALIB_CANDIDATES):
        if p and os.path.isfile(p):
            return p
    raise FileNotFoundError("No calibration JSON found. Set SO101_CALIB or create calibration.json.")


def list_ports() -> list[dict[str, str]]:
    """Discover USB serial ports paired with stable /dev/serial/by-id symlinks."""
    by_id = {os.path.realpath(p): p for p in sorted(glob.glob("/dev/serial/by-id/*"))}
    devs = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"), key=lambda p: (len(p), p))
    return [{"dev": d, "by_id": by_id.get(os.path.realpath(d), "")} for d in devs]


def resolve_port(port: str | None = None) -> str:
    """Resolve None, device path (/dev/ttyACM0, /dev/pts/3), or by-id substring -> path."""
    if port and os.path.exists(port):
        return port
    ports = list_ports()
    if not port:
        return (ports[0]["by_id"] or ports[0]["dev"]) if ports else "/dev/ttyACM0"
    for p in ports:
        if port.lower() in f"{p['by_id']} {p['dev']}".lower():
            return p["by_id"] or p["dev"]
    raise FileNotFoundError(f"No serial port matching {port!r}")


def _open_serial(port: str | None) -> int:
    fd = os.open(resolve_port(port), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0], a[1], a[2], a[3] = 0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0
    a[4] = a[5] = termios.B1000000
    a[6][termios.VMIN] = a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def _pack(mid: int, instr: int, params: bytes = b"") -> bytes:
    body = bytes([mid, len(params) + 2, instr]) + params
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def _txrx(fd: int, mid: int, instr: int, params: bytes = b"", expect: int = 0, timeout: float = 0.05) -> bytes:
    pkt = _pack(mid, instr, params)
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, pkt)
    buf, end = bytearray(), time.monotonic() + timeout
    while (rem := end - time.monotonic()) > 0:
        if not select.select([fd], [], [], min(0.01, rem))[0]:
            continue
        buf.extend(os.read(fd, 64))
        i = 0
        while i + 5 < len(buf):
            if buf[i : i + 2] != b"\xff\xff" or buf[i + 2] == 0xFF or buf[i + 3] < 2:
                i += 1
                continue
            stop = i + 4 + buf[i + 3]
            if stop > len(buf):
                break
            if ((~sum(buf[i + 2 : stop - 1])) & 0xFF) == buf[stop - 1]:
                frame = bytes(buf[i:stop])
                if frame != pkt and buf[i + 2] == mid and len(frame) - 6 == expect:
                    if select.select([fd], [], [], 0.001)[0]:
                        os.read(fd, 128)  # drain duplicate latency status packet
                    return frame[5:-1]
                i = stop
            else:
                i += 1
        del buf[:i]
    raise TimeoutError(f"Servo {mid} did not reply")


class SO101:
    """Minimal importable interface to the SO-101 arm (degrees for arm, 0..100% for gripper)."""

    def __init__(
        self,
        port: str | None = None,
        calib_path: str | None = None,
        release_on_exit: bool = False,
        read_only: bool = False,
    ):
        with open(_find_calib(calib_path)) as f:
            self.calib: dict[str, dict] = json.load(f)
        self.joints: list[str] = list(self.calib)
        self.release_on_exit = release_on_exit
        self.read_only = read_only
        self.port = resolve_port(port or os.environ.get("SO101_PORT"))
        self._fd = _open_serial(self.port)
        self._torqued: set[str] = set()

    def close(self) -> None:
        if self._fd >= 0:
            if self.release_on_exit:
                self.torque(False)
            os.close(self._fd)
            self._fd = -1

    def __enter__(self) -> "SO101": return self
    def __exit__(self, *_) -> None: self.close()

    def _to_pos(self, joint: str, raw: int) -> float:
        c = self.calib[joint]
        lo, hi = c["range_min"], c["range_max"]
        if joint == "gripper":
            pct = (raw - lo) / (hi - lo) * 100.0
            return 100.0 - pct if c.get("drive_mode") else pct
        sign = -1.0 if c.get("drive_mode") else 1.0
        return sign * (raw - (lo + hi) / 2.0) / STEPS_PER_DEG

    def _to_raw(self, joint: str, val: float) -> int:
        c = self.calib[joint]
        lo, hi = c["range_min"], c["range_max"]
        if joint == "gripper":
            pct = 100.0 - val if c.get("drive_mode") else val
            raw = round(lo + pct / 100.0 * (hi - lo))
        else:
            sign = -1.0 if c.get("drive_mode") else 1.0
            raw = round((lo + hi) / 2.0 + sign * val * STEPS_PER_DEG)
        return max(lo, min(hi, raw))

    def limits(self) -> dict[str, tuple[float, float]]:
        """Calibrated (min, max) bounds per joint in degrees (or 0..100% for gripper)."""
        return {
            j: tuple(sorted((self._to_pos(j, c["range_min"]), self._to_pos(j, c["range_max"]))))
            for j, c in self.calib.items()
        }

    def torque(self, on: bool, joints: list[str] | None = None) -> None:
        """Enable or disable torque on selected (or all) joints."""
        if on and self.read_only:
            raise PermissionError("SO101 opened read_only; cannot enable torque")
        for j in (joints or self.joints):
            _txrx(self._fd, self.calib[j]["id"], 0x03, bytes([TORQUE_EN, int(on)]))
            self._torqued.add(j) if on else self._torqued.discard(j)

    def state(self, joints: list[str] | None = None) -> dict[str, dict[str, float | int]]:
        """Read pos, raw ticks, velocity, load (%), voltage, and temp in one 8-byte read per servo."""
        out = {}
        for j in (joints or self.joints):
            b = _txrx(self._fd, self.calib[j]["id"], 0x02, bytes([PRESENT_POS, 8]), expect=8)
            p = int.from_bytes(b[0:2], "little")
            v = int.from_bytes(b[2:4], "little")
            l = int.from_bytes(b[4:6], "little")
            raw = -(p & 0x7FFF) if p & 0x8000 else p
            vel = -(v & 0x7FFF) if v & 0x8000 else v
            load = (-(l & 0x3FF) if l & 0x400 else (l & 0x3FF)) / 10.0
            out[j] = {"pos": self._to_pos(j, raw), "raw": raw, "vel": vel, "load": load, "volt": b[6] / 10.0, "temp": b[7]}
        return out

    def read(self, joints: list[str] | None = None) -> dict[str, float]:
        """Read current joint positions (degrees for arm, 0..100% for gripper)."""
        return {j: s["pos"] for j, s in self.state(joints).items()}

    def move(self, targets: dict[str, float] | None = None, **kwargs: float) -> dict[str, float]:
        """Command clamped joint targets via SYNC_WRITE; returns applied targets."""
        if self.read_only:
            raise PermissionError("SO101 opened read_only; cannot move")
        goals = {**(targets or {}), **kwargs}
        if not goals:
            return {}
        if need_torque := [j for j in goals if j not in self._torqued]:
            self.torque(True, need_torque)
        params, applied = bytearray([GOAL_POS, 2]), {}
        for j, val in goals.items():
            raw = self._to_raw(j, val)
            params.extend([self.calib[j]["id"], *raw.to_bytes(2, "little")])
            applied[j] = self._to_pos(j, raw)
        os.write(self._fd, _pack(0xFE, 0x83, bytes(params)))
        return applied


def _cli() -> None:
    cmd, *args = sys.argv[1:] or ["read"]
    if cmd == "ports":
        for p in list_ports():
            print(f"{p['dev']:<14} {p['by_id']}")
        return
    with SO101() as arm:
        if cmd == "read":
            for j, s in arm.state().items():
                u = "%" if j == "gripper" else "°"
                print(f"{j:<14} {s['pos']:+7.2f}{u}  raw={s['raw']:4d}  vel={s['vel']:+5d}  load={s['load']:+5.1f}%  {s['volt']:4.1f}V  {s['temp']:2d}C")
        elif cmd == "move":
            goals = dict(zip(args[0::2], map(float, args[1::2])))
            for j, pos in arm.move(goals).items():
                print(f"{j:<14} -> {pos:+7.2f}{'%' if j == 'gripper' else '°'}")
        elif cmd == "torque":
            arm.torque(args[0] == "on")
            print(f"Torque {'ON' if args[0] == 'on' else 'OFF'}")
        elif cmd == "limits":
            for j, (lo, hi) in arm.limits().items():
                u = "%" if j == "gripper" else "°"
                print(f"{j:<14} [{lo:+7.2f}{u}, {hi:+7.2f}{u}]")
        else:
            sys.exit("Usage: so101.py [ports | read | move JOINT VAL ... | torque on|off | limits]")


if __name__ == "__main__":
    _cli()
