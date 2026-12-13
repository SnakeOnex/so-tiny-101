#!/usr/bin/env python3
"""Minimal zero-dependency LeKiwi 3-wheel omni base controller (shares bus with so101.SO101)."""
import math, os, select, sys, termios, time
from so101 import PRESENT_POS, SO101, STEPS_PER_DEG, TORQUE_EN, _open_serial, _pack, _txrx, resolve_port

WHEELS = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
WHEEL_IDS = {"base_left_wheel": 7, "base_back_wheel": 8, "base_right_wheel": 9}
WHEEL_ANGLES = tuple(math.radians(a - 90.0) for a in (240.0, 0.0, 120.0))
WHEEL_RADIUS, BASE_RADIUS = 0.05, 0.125  # meters (standard LeKiwi geometry)
GOAL_VEL, MAX_RAW = 46, 3000


def vel_bytes(speed: int) -> bytes:
    """Encode signed velocity ticks/s into 16-bit little-endian sign-magnitude (STS3215)."""
    mag = min(abs(int(speed)), 0x7FFF)
    return (mag | 0x8000 if speed < 0 else mag).to_bytes(2, "little")


def body_to_wheels(
    vx: float,
    vy: float,
    omega: float,
    wheel_radius: float = WHEEL_RADIUS,
    base_radius: float = BASE_RADIUS,
    max_raw: int = MAX_RAW,
) -> dict[str, int]:
    """Map body velocity (vx m/s fwd, vy m/s left, omega deg/s CCW) -> raw wheel ticks/s."""
    w_rad = math.radians(omega)
    degps = [
        math.degrees((math.cos(a) * vx + math.sin(a) * vy + base_radius * w_rad) / wheel_radius)
        for a in WHEEL_ANGLES
    ]
    raw_f = [d * STEPS_PER_DEG for d in degps]
    peak = max(abs(r) for r in raw_f)
    if max_raw > 0 and peak > max_raw:
        scale = max_raw / peak
        raw_f = [r * scale for r in raw_f]
    return {name: int(round(r)) for name, r in zip(WHEELS, raw_f)}


def wheels_to_body(
    w_left: float,
    w_back: float,
    w_right: float,
    wheel_radius: float = WHEEL_RADIUS,
    base_radius: float = BASE_RADIUS,
) -> tuple[float, float, float]:
    """Map raw wheel ticks/s -> body velocity (vx m/s, vy m/s, omega deg/s) via exact 3x3 inverse."""
    lin = [math.radians(w / STEPS_PER_DEG) * wheel_radius for w in (w_left, w_back, w_right)]
    vx = (2.0 / 3.0) * sum(math.cos(a) * v for a, v in zip(WHEEL_ANGLES, lin))
    vy = (2.0 / 3.0) * sum(math.sin(a) * v for a, v in zip(WHEEL_ANGLES, lin))
    omega = math.degrees(sum(lin) / (3.0 * base_radius))
    return vx, vy, omega


class Base:
    """3-wheel holonomic base controller; borrows SO101's serial fd or opens its own."""

    def __init__(
        self,
        arm_or_port: SO101 | str | None = None,
        wheel_radius: float = WHEEL_RADIUS,
        base_radius: float = BASE_RADIUS,
        max_raw: int = MAX_RAW,
        release_on_exit: bool = False,
    ):
        if isinstance(arm_or_port, SO101):
            self._fd, self._owns_fd, self.port = arm_or_port._fd, False, arm_or_port.port
        else:
            self.port = resolve_port(arm_or_port or os.environ.get("SO101_PORT"))
            self._fd, self._owns_fd = _open_serial(self.port), True
        self.wheel_radius, self.base_radius, self.max_raw = wheel_radius, base_radius, max_raw
        self.release_on_exit = release_on_exit
        self._torqued = False

    def close(self) -> None:
        if self._fd >= 0:
            try:
                self.stop(release=self.release_on_exit)
            except Exception:
                pass
            if self._owns_fd:
                os.close(self._fd)
            self._fd = -1

    def __enter__(self) -> "Base": return self
    def __exit__(self, *_) -> None: self.close()

    def present(self, timeout: float = 0.02) -> bool:
        """Return True if all three wheel servos (IDs 7/8/9) answer PING."""
        for mid in WHEEL_IDS.values():
            try:
                _txrx(self._fd, mid, 0x01, timeout=timeout)
            except TimeoutError:
                return False
        return True

    def torque(self, on: bool) -> None:
        for mid in WHEEL_IDS.values():
            _txrx(self._fd, mid, 0x03, bytes([TORQUE_EN, int(on)]))
        self._torqued = on

    def state(self) -> dict[str, dict[str, float | int]]:
        """Read pos, vel (ticks/s), load (%), voltage, and temp in one 8-byte read per wheel."""
        out = {}
        for name, mid in WHEEL_IDS.items():
            b = _txrx(self._fd, mid, 0x02, bytes([PRESENT_POS, 8]), expect=8)
            p = int.from_bytes(b[0:2], "little")
            v = int.from_bytes(b[2:4], "little")
            l = int.from_bytes(b[4:6], "little")
            raw = -(p & 0x7FFF) if p & 0x8000 else p
            vel = -(v & 0x7FFF) if v & 0x8000 else v
            load = (-(l & 0x3FF) if l & 0x400 else (l & 0x3FF)) / 10.0
            out[name] = {"raw": raw, "vel": vel, "load": load, "volt": b[6] / 10.0, "temp": b[7]}
        return out

    def body_vel(self) -> tuple[float, float, float]:
        st = self.state()
        return wheels_to_body(*(st[w]["vel"] for w in WHEELS), self.wheel_radius, self.base_radius)

    def write_raw(self, raw: dict[str, int]) -> dict[str, int]:
        """Command raw wheel velocities (ticks/s) simultaneously via SYNC_WRITE."""
        if not self._torqued and any(raw.values()):
            self.torque(True)
        params = bytearray([GOAL_VEL, 2])
        for name in WHEELS:
            params.extend([WHEEL_IDS[name], *vel_bytes(raw.get(name, 0))])
        os.write(self._fd, _pack(0xFE, 0x83, bytes(params)))
        return {name: int(raw.get(name, 0)) for name in WHEELS}

    def drive(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0) -> dict[str, int]:
        """Drive at body velocity (vx m/s fwd, vy m/s left, omega deg/s CCW)."""
        return self.write_raw(body_to_wheels(vx, vy, omega, self.wheel_radius, self.base_radius, self.max_raw))

    def stop(self, release: bool = False) -> None:
        """Zero all wheel velocities immediately (and optionally disable torque)."""
        params = bytearray([GOAL_VEL, 2])
        for mid in WHEEL_IDS.values():
            params.extend([mid, 0, 0])
        os.write(self._fd, _pack(0xFE, 0x83, bytes(params)))
        if release:
            self.torque(False)


def drive_for(
    base: Base,
    vx: float,
    vy: float,
    omega: float,
    duration: float,
    hz: float = 50.0,
    ramp: float = 0.25,
    release: bool = False,
) -> None:
    """Drive at (vx, vy, omega) for `duration` seconds with cosine ramp-up/down & guaranteed stop."""
    dt, r = 1.0 / hz, min(ramp, max(0.0, duration * 0.5))
    t0 = next_t = time.monotonic()
    try:
        while (t := time.monotonic() - t0) < duration:
            if r > 1e-6 and t < r:
                s = 0.5 * (1.0 - math.cos(math.pi * t / r))
            elif r > 1e-6 and t > duration - r:
                s = 0.5 * (1.0 - math.cos(math.pi * max(0.0, duration - t) / r))
            else:
                s = 1.0
            base.drive(vx * s, vy * s, omega * s)
            next_t += dt
            if (rem := next_t - time.monotonic()) > 0:
                time.sleep(rem)
    except KeyboardInterrupt:
        pass
    finally:
        base.stop(release=release)


class KeyTeleop:
    """Non-blocking raw-terminal WASD+QE keyboard driver with deadman timeout & accel slew."""

    KEYS = {
        "w": (1.0, 0.0, 0.0), "s": (-1.0, 0.0, 0.0),
        "a": (0.0, 1.0, 0.0), "d": (0.0, -1.0, 0.0),
        "q": (0.0, 0.0, 1.0), "e": (0.0, 0.0, -1.0),
    }

    def __init__(
        self,
        lin_speed: float = 0.20,
        ang_speed: float = 45.0,
        max_accel: float = 0.8,
        max_ang_accel: float = 180.0,
        deadman_s: float = 0.6,
    ):
        self.lin_speed, self.ang_speed = lin_speed, ang_speed
        self.max_accel, self.max_ang_accel = max_accel, max_ang_accel
        self.deadman_s = deadman_s
        self._goal = [0.0, 0.0, 0.0]
        self._cmd = [0.0, 0.0, 0.0]
        self._last_key = 0.0
        self._old_tty = None

    def __enter__(self) -> "KeyTeleop":
        if sys.stdin.isatty():
            fd = sys.stdin.fileno()
            self._old_tty = termios.tcgetattr(fd)
            raw = termios.tcgetattr(fd)
            raw[3] &= ~(termios.ICANON | termios.ECHO)
            raw[6][termios.VMIN] = raw[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, raw)
        return self

    def __exit__(self, *_) -> None:
        if self._old_tty is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, self._old_tty)
            self._old_tty = None

    def step(self, dt: float) -> tuple[float, float, float] | None:
        """Poll stdin & return slew-limited (vx, vy, omega), or None when user quits (x / Ctrl-C)."""
        now = time.monotonic()
        if sys.stdin.isatty():
            fd = sys.stdin.fileno()
            while select.select([fd], [], [], 0.0)[0]:
                ch = os.read(fd, 1).decode("latin1", errors="ignore").lower()
                if not ch:
                    break
                if ch in ("x", "\x03"):
                    return None
                if ch == " ":
                    self._goal = [0.0, 0.0, 0.0]
                    self._last_key = 0.0
                elif ch in ("+", "="):
                    self.lin_speed = min(0.50, self.lin_speed * 1.2)
                    self.ang_speed = min(120.0, self.ang_speed * 1.2)
                elif ch == "-":
                    self.lin_speed = max(0.05, self.lin_speed / 1.2)
                    self.ang_speed = max(15.0, self.ang_speed / 1.2)
                elif ch in self.KEYS:
                    kx, ky, kw = self.KEYS[ch]
                    self._goal = [kx * self.lin_speed, ky * self.lin_speed, kw * self.ang_speed]
                    self._last_key = now
        if self._last_key and (now - self._last_key) > self.deadman_s:
            self._goal = [0.0, 0.0, 0.0]
        limits = (self.max_accel * dt, self.max_accel * dt, self.max_ang_accel * dt)
        for i in range(3):
            diff = self._goal[i] - self._cmd[i]
            self._cmd[i] += max(-limits[i], min(limits[i], diff))
        return self._cmd[0], self._cmd[1], self._cmd[2]


def _cli() -> None:
    cmd, *args = sys.argv[1:] or ["read"]
    with Base() as base:
        if cmd == "read":
            st = base.state()
            for name, s in st.items():
                print(f"{name:<17} vel={s['vel']:+6d}  load={s['load']:+5.1f}%  {s['volt']:4.1f}V  {s['temp']:2d}C")
            vx, vy, om = wheels_to_body(*(st[w]["vel"] for w in WHEELS), base.wheel_radius, base.base_radius)
            print(f"Body:             vx={vx:+.3f} m/s  vy={vy:+.3f} m/s  omega={om:+.1f} deg/s")
        elif cmd == "drive" and len(args) >= 3:
            vx, vy, om = map(float, args[:3])
            dur = float(args[3]) if len(args) >= 4 else 1.0
            print(f"Driving vx={vx:+.2f} m/s  vy={vy:+.2f} m/s  omega={om:+.1f} deg/s  for {dur:.2f}s...")
            drive_for(base, vx, vy, om, dur)
        elif cmd == "keys":
            lin = float(args[0]) if len(args) >= 1 else 0.20
            ang = float(args[1]) if len(args) >= 2 else 45.0
            print(f"WASD=move  Q/E=rotate  Space=stop  +/-=speed  x=quit  (lin={lin:.2f} m/s, ang={ang:.0f} deg/s)", flush=True)
            hz, dt = 50.0, 1.0 / 50.0
            with KeyTeleop(lin_speed=lin, ang_speed=ang) as keys:
                next_t = time.monotonic()
                try:
                    while (v := keys.step(dt)) is not None:
                        base.drive(*v)
                        next_t += dt
                        if (rem := next_t - time.monotonic()) > 0:
                            time.sleep(rem)
                except KeyboardInterrupt:
                    pass
        elif cmd == "stop":
            base.stop(release=True)
            print("Base stopped (torque OFF).")
        else:
            sys.exit("Usage: base.py [read | drive VX VY OMEGA [SEC] | keys [LIN_M_S] [ANG_DEG_S] | stop]")


if __name__ == "__main__":
    _cli()
