# so101-minimal

Zero-dependency Python controller and real-time control loop for the Hugging Face LeRobot **SO-101** robot arm (6× Feetech STS3215 servos on a half-duplex 1 Mbps serial bus).

- **Standard library only** — no `pyserial`, no `feetech-servo-sdk`, no `lerobot`, no `pip install`.
- **Direct POSIX `termios` I/O** (`os.open` + `termios` `B1000000` + `select`), ~120 Hz full-arm telemetry reads and sub-millisecond `SYNC_WRITE` moves.
- **Layered for higher-level robotics** (IK, trajectory tracking, policies): clean importable `SO101` hardware object + fixed-rate `run()` control loop.
- **LeRobot-compatible calibration** — reads standard LeRobot calibration JSON directly and clamps all commands to calibrated joint limits.

> Linux / macOS only (uses POSIX `termios`).

## Files

| File | Purpose |
| --- | --- |
| `so101.py` | Raw serial protocol, calibration/clamping, `SO101` library class, and quick CLI |
| `control.py` | Fixed-rate control loop (`run`), cosine ease (`move_to`), and step logger (`log_state`) |
| `fake_bus.py` | Zero-dep PTY emulator for 6× STS3215 servos (offline testing with TX echo & duplicate packets) |
| `calibration.example.json` | Example LeRobot-format calibration schema |

## Setup

1. **Serial port permissions** (Linux):
   ```bash
   sudo chmod 666 /dev/ttyACM0
   # or permanently (re-login required; use `dialout` on Ubuntu/Debian, `uucp` on Arch):
   sudo usermod -aG uucp $USER
   ```

2. **Calibration file**:
   `so101.py` looks for a LeRobot-format calibration JSON in order:
   1. Explicit `calib_path` argument to `SO101(...)`
   2. `SO101_CALIB` environment variable
   3. `./calibration.json` next to `so101.py` (git-ignored)
   4. `~/fun/lerobot/calibration/robots/so101_follower/my_awesome_follower_arm.json`

   See `calibration.example.json` for the expected format.

## Units & Safety

- **Arm joints** (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`): **degrees (`°`)** centered at `(range_min + range_max) / 2` (4096 ticks/rev).
- **Gripper** (`gripper`): **`0%` (closed / `range_min`) → `100%` (open / `range_max`)**.
- **Clamping**: Every `move()` clamps targets to `[range_min, range_max]` before writing to the bus.
- **Deliberate torque**: Reading never enables torque; `move()` enables torque only on joints actually commanded.

## CLI Usage

```bash
python3 so101.py read                              # positions, raw ticks, velocity, voltage, temp
python3 so101.py limits                            # calibrated joint bounds
python3 so101.py move shoulder_pan 10 gripper 50   # move one or more joints
python3 so101.py torque off                        # relax all joints
```

Override port or calibration with environment variables:
```bash
SO101_PORT=/dev/ttyUSB0 SO101_CALIB=./calibration.json python3 so101.py read
```

Built-in control loop demos:
```bash
python3 control.py wave      # ±15° shoulder_pan sine wave around current pose
python3 control.py gripper   # two smooth 0% → 100% → 0% gripper cycles
```

## Library Usage

### Direct hardware interface (`so101.py`)

```python
from so101 import SO101

with SO101(release_on_exit=False) as arm:
    bounds = arm.limits()                         # {'shoulder_pan': (-119.9, 119.9), ..., 'gripper': (0.0, 100.0)}
    q = arm.read()                                # {'shoulder_pan': -16.5, ..., 'gripper': 1.2}
    st = arm.state()                              # includes raw, vel, volt, temp (single 8-byte read/servo)

    arm.move({"shoulder_pan": 10.0}, gripper=50)  # clamped, simultaneous SYNC_WRITE
    arm.torque(False)
```

### Real-time control loop (`control.py`)

Write any policy as a function, lambda, or stateful class implementing `__call__(self, t, q) -> dict[str, float] | None`:

```python
import math
from so101 import SO101
from control import run, move_to, log_state

class SinePolicy:
    def __init__(self, center: float, amp: float = 15.0):
        self.center, self.amp = center, amp

    def __call__(self, t: float, q: dict[str, float]) -> dict[str, float]:
        log_state(t, q, n_th=5)  # print every 5th tick (10 Hz at 50 Hz loop)
        return {"shoulder_pan": self.center + self.amp * math.sin(2 * math.pi * 0.25 * t)}

with SO101() as arm:
    move_to(arm, {"shoulder_pan": 0.0, "gripper": 0.0}, duration=2.0)
    trace = run(arm, SinePolicy(0.0), duration=6.0, hz=50.0, max_speed=60.0, record=True)
```

`run()` provides drift-free pacing (`time.monotonic()`), per-joint slew-rate limiting (`max_speed`), thermal (`< 65°C`) and debounced low-voltage (`< 3.5V` for 5 consecutive ticks) protection, clean `Ctrl-C` exit, and optional `(t, q_meas, q_cmd)` recording.

## Testing Without Hardware

Start the PTY emulator in one terminal:
```bash
python3 fake_bus.py
# Fake SO-101 bus listening on /dev/pts/3 (echo=True, dup=True)
```

Point `so101.py` or `control.py` at the printed PTY:
```bash
SO101_PORT=/dev/pts/3 SO101_CALIB=./calibration.example.json python3 so101.py read
SO101_PORT=/dev/pts/3 SO101_CALIB=./calibration.example.json python3 control.py wave
```

## Taste

Design principles guiding this codebase:

- **Zero dependencies by default.** If the Python standard library can talk to the hardware directly (`os` + `termios` + `select`), don't pull in an SDK stack. Every line between your policy and the copper wire should be readable in one sitting.
- **Minimal, not naive.** Cut ceremony (config frameworks, giant CLI parsers, speculative abstractions), never cut hardware-critical invariants: calibrated joint clamping, deliberate torque enabling, half-duplex TX echo & duplicate-packet tolerance, slew-rate limiting, and thermal/voltage safety.
- **Small, sharp abstraction boundaries.** Each file owns one job and exposes the smallest useful surface to the layer above it:
  - `so101.py` owns the wire, registers, and calibration (`read`, `state`, `move`, `torque`, `limits`).
  - `control.py` owns time, pacing, and safety (`run`, `move_to`) and takes any callable `policy(t, q) -> setpoints | None` — plain function, lambda, or stateful `__call__` class (IK, trajectory tracker, learned policy).
  - Higher layers (kinematics, planners, missions) never touch bytes, registers, or `termios`.
- **Dual-use modules.** Every layer works both as an importable library and as a one-off CLI script for quick bench testing.
- **Keep loops pure; make side effects opt-in.** `run()` does no printing on its own — logging (`log_state`) is a separate helper a policy can call when desired.
- **Respect the bus.** Read contiguous registers in one transaction (8 bytes/servo for full telemetry at ~120 Hz), broadcast goals in a single `SYNC_WRITE`, and track torque state lazily so real-time loops don't waste round-trips.
- **Test at the wire boundary.** `fake_bus.py` speaks the actual binary protocol over a POSIX PTY (including hardware quirks like echo and duplicate status frames), so offline tests exercise the exact same code path as the real arm.
