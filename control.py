#!/usr/bin/env python3
"""Minimal real-time control loop layer on top of so101.SO101."""
import math, sys, time
from collections.abc import Callable
from so101 import SO101

Policy = Callable[[float, dict[str, float]], dict[str, float] | None]


SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow",
         "wrist_flex": "wflex", "wrist_roll": "wroll", "gripper": "grip"}


def log_state(t: float, q: dict[str, float], extra: str = "", n_th: int = 5) -> None:
    """Print one line of joint state every `n_th` calls (resets automatically on new episode)."""
    n = 0 if t < getattr(log_state, "_t", -1.0) else getattr(log_state, "_n", 0)
    log_state._t, log_state._n = t, n + 1
    if n % max(1, n_th) == 0:
        vals = " ".join(f"{SHORT.get(j, j)}:{q[j]:+6.1f}{'%' if j == 'gripper' else '°'}" for j in q)
        print(f"t={t:5.2f}s | {vals}{f' | {extra}' if extra else ''}", flush=True)


def run(
    arm: SO101,
    policy: Policy,
    duration: float | None = None,
    hz: float = 50.0,
    max_speed: float | None = 60.0,
    max_load: float | None = 70.0,
    release: bool = False,
    record: bool = False,
) -> list[tuple[float, dict[str, float], dict[str, float]]]:
    """Run `policy(t, q) -> setpoints | None` at fixed rate with slew, thermal & collision-stall safety."""
    dt, step = 1.0 / hz, (None if max_speed is None else max_speed * (1.0 / hz))
    cmd, trace, low_v, stall = {}, [], 0, {}
    t0 = next_t = time.monotonic()
    try:
        while True:
            t = time.monotonic() - t0
            if duration is not None and t >= duration:
                break
            st = arm.state()
            for j, s in st.items():
                if s["temp"] >= 65 or s["volt"] > 14.0:
                    raise RuntimeError(f"Safety halt on {j}: {s['volt']:.1f}V {s['temp']}C")
            low_v = low_v + 1 if any(s["volt"] < 3.5 for s in st.values()) else 0
            if low_v >= 5:
                raise RuntimeError(f"Safety halt: sustained low voltage ({min(s['volt'] for s in st.values()):.1f}V)")
            q = {j: s["pos"] for j, s in st.items()}
            if max_load is not None:
                for j in cmd:
                    if j == "gripper":
                        continue
                    err = cmd[j] - q[j]
                    stall[j] = stall.get(j, 0) + 1 if (abs(st[j]["load"]) >= max_load and abs(err) >= 3.0) else 0
                    if stall[j] >= 4:
                        arm.move({k: q[k] for k in cmd})
                        raise RuntimeError(f"Collision halt on {j}: load={st[j]['load']:+.1f}% err={err:+.1f}°")
            target = policy(t, q)
            if target is None:
                break
            out = {}
            for j, goal in target.items():
                prev = cmd.get(j, q[j])
                out[j] = goal if step is None else prev + max(-step, min(step, goal - prev))
            cmd = out
            if out:
                arm.move(out)
            if record:
                trace.append((t, q, out))
            next_t += dt
            if (rem := next_t - time.monotonic()) > 0:
                time.sleep(rem)
    except KeyboardInterrupt:
        pass
    finally:
        if release:
            arm.torque(False)
    return trace


def move_to(
    arm: SO101,
    target: dict[str, float],
    duration: float = 2.0,
    hz: float = 50.0,
    max_speed: float = 120.0,
    trim: bool = True,
    max_load: float | None = 70.0,
) -> None:
    """Smooth cosine ease-in/out to `target` + damped steady-state gravity-sag trim on arm joints."""
    q0 = arm.read(list(target))
    if max_speed and target:
        max_dq = max(abs(g - q0[j]) for j, g in target.items())
        duration = max(duration, max_dq * math.pi / (2.0 * max_speed))
    def ease(t: float, _q: dict[str, float]) -> dict[str, float]:
        s = 0.5 * (1.0 - math.cos(math.pi * min(1.0, t / max(duration, 1e-6))))
        return {j: q0[j] + s * (g - q0[j]) for j, g in target.items()}
    run(arm, ease, duration=duration + 1.0 / hz, hz=hz, max_speed=max_speed, max_load=max_load)
    arm_js = [j for j in target if j != "gripper"]
    if trim and arm_js:
        bias = {j: 0.0 for j in arm_js}
        for _ in range(10):
            time.sleep(0.04)
            st = arm.state(arm_js)
            if max_load is not None and any(abs(st[j]["load"]) >= max_load for j in arm_js):
                arm.move({j: st[j]["pos"] for j in arm_js})
                break
            if max(abs(target[j] - st[j]["pos"]) for j in arm_js) < 0.7:
                break
            for j in arm_js:
                if abs(st[j]["load"]) < 45.0:
                    bias[j] = max(-12.0, min(12.0, bias[j] + 0.5 * (target[j] - st[j]["pos"])))
            arm.move({j: target[j] + bias[j] for j in arm_js})


if __name__ == "__main__":
    demo = sys.argv[1] if len(sys.argv) > 1 else "wave"
    with SO101() as arm:
        if demo == "wave":
            q0 = arm.read(["shoulder_pan"])["shoulder_pan"]
            def wave(t, q):
                log_state(t, q)
                return {"shoulder_pan": q0 + 15.0 * math.sin(2 * math.pi * 0.25 * t)}
            run(arm, wave, duration=4.0)
        elif demo == "gripper":
            def grip(t, q):
                log_state(t, q)
                return {"gripper": 50.0 * (1.0 - math.cos(0.5 * math.pi * t))}
            run(arm, grip, duration=8.0, max_speed=120.0)
        else:
            sys.exit("Usage: control.py [wave | gripper]")
