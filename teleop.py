#!/usr/bin/env python3
"""Leader -> follower teleoperation as a control.py policy (zero dependencies)."""
import argparse, contextlib, os, sys, time
from base import Base, KeyTeleop
from control import SHORT, log_state, move_to, run
from so101 import SO101, list_ports, resolve_port

LEADER_CALIB_CANDIDATES = (
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "leader_calibration.json"),
    os.path.expanduser("~/fun/lerobot/calibration/teleoperators/so_leader/my_awesome_leader_arm.json"),
    os.path.expanduser("~/fun/lerobot/calibration/teleoperators/so101_leader/my_awesome_leader_arm.json"),
)


def find_leader_calib(path: str | None = None) -> str:
    for p in (path, os.environ.get("SO101_LEADER_CALIB"), *LEADER_CALIB_CANDIDATES):
        if p and os.path.isfile(p):
            return p
    raise FileNotFoundError("No leader calibration JSON found. Set SO101_LEADER_CALIB or pass --leader-calib.")


def resolve_pair(follower_port: str | None = None, leader_port: str | None = None) -> tuple[str, str]:
    """Resolve distinct (follower_port, leader_port) from args, env vars, or discovered serial ports."""
    f_port = resolve_port(follower_port or os.environ.get("SO101_PORT"))
    l_arg = leader_port or os.environ.get("SO101_LEADER_PORT")
    if l_arg:
        l_port = resolve_port(l_arg)
    else:
        f_real = os.path.realpath(f_port)
        others = [p["by_id"] or p["dev"] for p in list_ports() if os.path.realpath(p["dev"]) != f_real]
        if not others:
            raise FileNotFoundError("Only one serial port found; connect leader arm or pass --leader.")
        l_port = others[0]
    if os.path.realpath(f_port) == os.path.realpath(l_port):
        raise ValueError(f"Follower and leader resolved to the same serial port: {f_port}")
    return f_port, l_port


class TeleopPolicy:
    """Stateful control.run() policy: tracks leader joint angles with optional EMA smoothing & base keys."""

    def __init__(
        self,
        leader: SO101,
        alpha: float = 1.0,
        log_every: int = 10,
        base: Base | None = None,
        keys: KeyTeleop | None = None,
    ):
        self.leader = leader
        self.alpha = max(0.01, min(1.0, alpha))
        self.log_every = log_every
        self.base, self.keys = base, keys
        self._filt: dict[str, float] | None = None
        self._last_t: float | None = None

    def __call__(self, t: float, q: dict[str, float]) -> dict[str, float] | None:
        raw = self.leader.read()
        if self._filt is None or self.alpha >= 1.0:
            self._filt = dict(raw)
        else:
            a = self.alpha
            self._filt = {j: a * raw[j] + (1.0 - a) * self._filt[j] for j in raw}
        extra = ""
        if self.base is not None and self.keys is not None:
            dt = 0.02 if self._last_t is None else max(1e-3, min(0.2, t - self._last_t))
            v = self.keys.step(dt)
            if v is None:
                self.base.stop()
                return None
            self.base.drive(*v)
            if any(abs(x) > 1e-3 for x in v):
                extra = f"base=({v[0]:+.2f},{v[1]:+.2f},{v[2]:+.0f}°/s)"
        self._last_t = t
        if self.log_every > 0:
            log_state(t, self._filt, extra=extra, n_th=self.log_every)
        return self._filt


def teleop(
    follower: SO101,
    leader: SO101,
    hz: float = 50.0,
    max_speed: float = 180.0,
    engage_s: float = 1.5,
    alpha: float = 1.0,
    release: bool = False,
    record: bool = False,
    log_every: int = 10,
    base: Base | None = None,
    lin_speed: float = 0.20,
    ang_speed: float = 45.0,
) -> list[tuple[float, dict[str, float], dict[str, float]]]:
    """Soft-engage follower to leader pose, then stream leader -> follower via control.run()."""
    leader.torque(False)
    if engage_s > 0:
        move_to(follower, leader.read(), duration=engage_s, hz=hz, max_speed=min(max_speed, 120.0), trim=False)
    ctx = KeyTeleop(lin_speed=lin_speed, ang_speed=ang_speed) if base is not None else contextlib.nullcontext(None)
    try:
        with ctx as keys:
            policy = TeleopPolicy(leader, alpha=alpha, log_every=log_every, base=base, keys=keys)
            return run(follower, policy, hz=hz, max_speed=max_speed, release=release, record=record)
    finally:
        if base is not None:
            base.stop(release=release)


def _dry_run(follower: SO101, leader: SO101, hz: float = 10.0) -> None:
    dt = 1.0 / hz
    try:
        while True:
            qf, ql = follower.read(), leader.read()
            line = " ".join(
                f"{SHORT.get(j, j)}:{ql[j]:+6.1f}→{qf[j]:+6.1f}{'%' if j == 'gripper' else '°'}"
                for j in ql
            )
            print(line, flush=True)
            time.sleep(dt)
    except KeyboardInterrupt:
        pass


def _cli() -> None:
    ap = argparse.ArgumentParser(description="SO-101 leader -> follower teleoperation")
    ap.add_argument("--follower", help="Follower serial port path or by-id substring (env: SO101_PORT)")
    ap.add_argument("--leader", help="Leader serial port path or by-id substring (env: SO101_LEADER_PORT)")
    ap.add_argument("--follower-calib", help="Follower calibration JSON (env: SO101_CALIB)")
    ap.add_argument("--leader-calib", help="Leader calibration JSON (env: SO101_LEADER_CALIB)")
    ap.add_argument("--hz", type=float, default=50.0, help="Control loop rate in Hz (default: 50)")
    ap.add_argument("--max-speed", type=float, default=180.0, help="Slew-rate limit in deg/s or %%/s (default: 180)")
    ap.add_argument("--engage", type=float, default=1.5, help="Soft-engage cosine duration in s (0 to skip)")
    ap.add_argument("--alpha", type=float, default=1.0, help="EMA smoothing factor in (0, 1] (default: 1.0 = off)")
    ap.add_argument("--base", action="store_true", help="Also drive LeKiwi omni base on same bus via WASD+QE keys")
    ap.add_argument("--lin-speed", type=float, default=0.20, help="Base linear speed in m/s (default: 0.20)")
    ap.add_argument("--ang-speed", type=float, default=45.0, help="Base angular speed in deg/s (default: 45)")
    ap.add_argument("--release", action="store_true", help="Disable follower torque on exit")
    ap.add_argument("--dry-run", action="store_true", help="Print leader→follower poses without moving follower")
    ap.add_argument("--quiet", action="store_true", help="Suppress periodic joint state logging")
    args = ap.parse_args()

    f_port, l_port = resolve_pair(args.follower, args.leader)
    l_calib = find_leader_calib(args.leader_calib)
    print(f"follower: {f_port}", flush=True)
    print(f"leader:   {l_port} (calib: {os.path.basename(l_calib)})", flush=True)

    with SO101(port=f_port, calib_path=args.follower_calib) as follower, \
         SO101(port=l_port, calib_path=l_calib, read_only=True) as leader:
        if args.dry_run:
            _dry_run(follower, leader)
        else:
            b_ctx = Base(follower, release_on_exit=args.release) if args.base else contextlib.nullcontext(None)
            with b_ctx as base:
                if base is not None:
                    print(f"base:     WASD=move Q/E=rotate Space=stop +/-=speed x=quit (lin={args.lin_speed:.2f} m/s, ang={args.ang_speed:.0f}°/s)", flush=True)
                print("Engaging... (Ctrl-C to stop)", flush=True)
                teleop(
                    follower,
                    leader,
                    hz=args.hz,
                    max_speed=args.max_speed,
                    engage_s=args.engage,
                    alpha=args.alpha,
                    release=args.release,
                    log_every=0 if args.quiet else 10,
                    base=base,
                    lin_speed=args.lin_speed,
                    ang_speed=args.ang_speed,
                )


if __name__ == "__main__":
    _cli()
