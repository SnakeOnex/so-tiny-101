#!/usr/bin/env python3
"""Minimal arm + base mission sequences for LeKiwi (SO-101 + 3-wheel omni base)."""
import math, sys, time
from base import Base, drive_for
from control import move_to
from so101 import SO101

PARK = {"shoulder_pan": 0.0, "shoulder_lift": -95.0, "elbow_flex": 90.0, "wrist_flex": 60.0, "wrist_roll": 0.0}
RAISE = {"shoulder_pan": 0.0, "shoulder_lift": -15.0, "elbow_flex": -15.0, "wrist_flex": 25.0, "wrist_roll": 0.0}


def drive_dist(base: Base, dx: float, dy: float = 0.0, speed: float = 0.12, ramp: float = 0.2) -> None:
    """Open-loop translation by (dx, dy) meters, compensating for drive_for's cosine ramp."""
    dist = math.hypot(dx, dy)
    if dist < 1e-4:
        return
    dur = dist / speed + ramp if dist / speed >= ramp else 2.0 * dist / speed
    drive_for(base, speed * dx / dist, speed * dy / dist, 0.0, dur, ramp=ramp)


def scout(arm: SO101, base: Base) -> None:
    """Park -> fwd 10cm -> raise arm & look left/right -> reverse 20cm -> park & torque off."""
    print("1. Park position")
    move_to(arm, PARK, duration=2.0)

    print("2. Forward 10 cm")
    drive_dist(base, dx=+0.10)

    print("3. Raise arm")
    move_to(arm, RAISE, duration=1.8)

    print("4. Look left & right")
    move_to(arm, {"shoulder_pan": -45.0}, duration=1.0)  # +Y = left
    time.sleep(0.3)
    move_to(arm, {"shoulder_pan": +45.0}, duration=1.6)  # -Y = right
    time.sleep(0.3)
    move_to(arm, {"shoulder_pan": 0.0}, duration=1.0)

    print("5. Reverse 20 cm")
    drive_dist(base, dx=-0.20)

    print("6. Park & torque off")
    move_to(arm, PARK, duration=2.0)
    arm.torque(False)
    base.stop(release=True)


MISSIONS = {"scout": scout}


def main() -> None:
    name = sys.argv[1] if len(sys.argv) > 1 else "scout"
    if name not in MISSIONS:
        sys.exit(f"Usage: missions.py [{' | '.join(MISSIONS)}]")
    with SO101() as arm, Base(arm) as base:
        if not base.present():
            sys.exit("Base wheels (IDs 7/8/9) not responding on bus.")
        MISSIONS[name](arm, base)


if __name__ == "__main__":
    main()
