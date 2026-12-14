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
| `base.py` | LeKiwi 3-wheel omni base controller (`Base`, kiwi kinematics, `drive_for`, `KeyTeleop`) sharing `SO101`'s bus |
| `setup_wheels.py` | One-time LeKiwi wheel ID (7/8/9) & velocity-mode provisioning helper |
| `control.py` | Fixed-rate control loop (`run`), cosine ease (`move_to`), and step logger (`log_state`) |
| `teleop.py` | Leader → follower teleoperation as a `control.py` policy (`TeleopPolicy`, `teleop`) |
| `kinematics.py` | Exact URDF forward kinematics (`fk`, `pose`) & 5-DOF Damped Least Squares IK (`ik`, `ik_check`, `top_down`) |
| `camera.py` | Zero-dep Linux V4L2 camera driver (`mmap` + drain thread): `latest()`, `snap()`, & live `get_ctrl`/`set_ctrl` |
| `table.py` | Camera↔tabletop calibration (`table.json`): 3D `P = K[R|t]` or 2D `H` via hands-free 8-pose mission |
| `missions.py` | Composed arm + base routines (`scout`, `PARK` / `RAISE`, ramp-compensated `drive_dist`) |
| `web.py` | Zero-dep browser UI (`:8080`): live 30 FPS MJPEG (`base`/`wrist`), WASD/touch drive, smooth 50 Hz arm control, V4L2 camera tuner, & AI prompt box |
| `agent.py` | Zero-dep OpenRouter multimodal vision + tool-calling agent (`deepseek/deepseek-v4.1-flash-1214`) |
| `bot.py` | Safe agent CLI harness, atomic `pick`/`place` macros, `--snap`, & warm Unix-socket + web daemon (`serve`) |
| `AGENT_PROMPT.md` | Agent instructions for fast pick-and-place via `bot.py` |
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
python3 so101.py ports                             # discover USB serial ports & stable by-id paths
python3 so101.py read                              # positions, raw ticks, velocity, voltage, temp
python3 so101.py limits                            # calibrated joint bounds
python3 so101.py move shoulder_pan 10 gripper 50   # move one or more joints
python3 so101.py torque off                        # relax all joints
```

Override port (exact path or `by-id` substring) or calibration with environment variables:
```bash
SO101_PORT=5AB0157698 SO101_CALIB=./calibration.json python3 so101.py read
```

Built-in control loop, teleop, kinematics & camera commands:
```bash
python3 control.py wave                  # ±15° shoulder_pan sine wave around current pose
python3 control.py gripper               # two smooth 0% → 100% → 0% gripper cycles
python3 teleop.py --dry-run              # verify leader → follower poses without moving follower
python3 teleop.py                        # soft-engage & stream leader → follower at 50 Hz
python3 teleop.py --base                 # stream leader → follower + WASD/QE base control on one bus
python3 setup_wheels.py scan             # scan bus (IDs 1..20) and show servo modes/telemetry
python3 setup_wheels.py set left         # assign single connected wheel to left(7)/back(8)/right(9) + VEL mode
python3 base.py read                     # wheel vel/load/V/temp + estimated body (vx, vy, omega)
python3 base.py drive 0.15 0 0 1.0       # smooth cosine-ramped timed move with guaranteed stop
python3 base.py keys                     # interactive WASD + Q/E keyboard drive with deadman stop
python3 missions.py scout                # park -> fwd 10cm -> raise & look L/R -> rev 20cm -> park & torque off
python3 kinematics.py fk                 # read arm & print gripper tip (x, y, z, pitch, roll)
python3 kinematics.py ik 0.22 0 0.05 -90 # dry-run IK solve (meters, pitch deg)
python3 kinematics.py goto 0.22 0 0.05 -90  # solve IK & smoothly ease arm to target
python3 camera.py list                   # discover V4L2 capture cameras & stable by-id paths
python3 camera.py snap Innomaker out.jpg # capture a fresh JPEG frame (optional WxH)
python3 camera.py bench                  # benchmark live FPS & JPEG validity on all cameras
python3 table.py calibrate               # hands-free 8-pose 3D P=K[R|t] (or --flat 4-pose) calibration -> table.json
python3 bot.py serve                     # warm daemon + web UI (:8080) with live MJPEG, drive/arm controls & AI prompt
python3 bot.py state --snap              # tip pose, gripper pos/load, + instant dual-camera snap
python3 bot.py pick px:320,240 0.00      # atomic hover -> descend -> grip -> verify -> lift -> snap
python3 bot.py place px:460,200 0.08     # atomic approach -> descend -> release -> retreat -> snap
```

## Library Usage

### Direct hardware interface (`so101.py`)

```python
from so101 import SO101

with SO101(release_on_exit=False) as arm:
    bounds = arm.limits()                         # {'shoulder_pan': (-119.9, 119.9), ..., 'gripper': (0.0, 100.0)}
    q = arm.read()                                # {'shoulder_pan': -16.5, ..., 'gripper': 1.2}
    st = arm.state()                              # includes raw, vel, load, volt, temp (single 8-byte read/servo)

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

## Kinematics

`kinematics.py` implements exact URDF forward kinematics (`fk`, `pose`) and Damped Least Squares inverse kinematics (`ik`, `ik_check`, and `top_down`) from `base_link` to the gripper pinch center (`gripper_frame_link`) in pure Python stdlib (~0.31 ms per warm-start solve, sub-millimeter accuracy).

- **Coordinate frame (`base_link`, meters):** `+X` forward, `+Y` left, `+Z` up (base bottom at `z = 0`).
- **5-DOF parameterization:** Because the SO-101 has 5 arm joints (`shoulder_pan` selects the arm's vertical plane, so gripper yaw cannot be set independently of `(x, y)`), `ik()` targets the 5 achievable degrees of freedom instead of fighting an over-constrained 6-DOF pose:
  - `(x, y, z)` — 3D tip position in meters
  - `pitch` *(optional)* — vertical approach angle in degrees (`0°` horizontal, `-90°` straight down, `+90°` straight up)
  - `roll` *(optional)* — `wrist_roll` angle in degrees (held fixed when omitted so the wrist doesn't drift)
- **Top-down grasping (`top_down(x, y, z, yaw=0)`):** Sets `pitch = -90°` and counter-rotates `wrist_roll` against `shoulder_pan` so `yaw` stays in world/table coordinates regardless of `(x, y)`, returning full `ik_check` reachability diagnostics.
- **Warm-start & limits:** Pass `q_init=q` in real-time loops for continuous branch tracking with no elbow flips, and `limits=arm.limits()` to stay strictly within calibrated bounds.

```python
import math
from so101 import SO101
from control import run, move_to, log_state
from kinematics import pose, ik

with SO101() as arm:
    lim = arm.limits()
    print("Current tip:", pose(arm.read()))

    # Move to tabletop start point (x=22cm, y=0, z=6cm, pointing straight down)
    move_to(arm, ik((0.22, 0.0, 0.06), pitch=-90.0, limits=lim), duration=2.0)

    # Track a 4cm-radius tabletop circle at 50 Hz
    def circle(t, q):
        ang = 2 * math.pi * 0.25 * t
        target = (0.22 + 0.04 * math.cos(ang), 0.04 * math.sin(ang), 0.06)
        log_state(t, q, f"xy=({target[0]*1000:.0f},{target[1]*1000:.0f})mm")
        return ik(target, q, pitch=-90.0, roll=0.0, limits=lim)

    run(arm, circle, duration=4.0)
```

## Camera

`camera.py` streams directly from Linux V4L2 (`ctypes` ioctls + `mmap`, no OpenCV) with a background drain thread so USB buffers never go stale. It exposes two read primitives:

- `latest()` — O(1) non-blocking `(bytes, ts_monotonic, seq)` for real-time loops / VLAs.
- `snap()` — blocks for a brand-new frame captured strictly after the call (zero stale-buffer lag for post-motion agent snapshots).

```python
from camera import Camera, list_cameras

print(list_cameras())
with Camera("Innomaker", width=640, height=480, fps=30) as cam:
    jpeg, ts, seq = cam.latest()  # instant O(1) read
    fresh_jpeg = cam.snap()       # guaranteed post-call frame
```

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
  - `control.py` owns time, pacing, and safety (`run`, `move_to`) and takes any callable `policy(t, q) -> setpoints | None` — plain function, lambda, or stateful `__call__` class (teleop, IK, trajectory tracker, learned policy).
  - `teleop.py` composes `so101.py` + `control.py` (`TeleopPolicy`, `teleop`) with soft-engage and read-only leader safety.
  - `kinematics.py` owns 3D geometry (`fk`, `pose`, `ik`, `ik_check`, `top_down`) with zero hardware or loop coupling.
  - `camera.py` owns V4L2 video capture (`latest`, `snap`) with zero arm or OpenCV coupling.
  - `table.py` owns camera↔tabletop geometry (`solve_homography`, `solve_proj`, `pixel_to_xy`, `xyz_to_pixel`) and hands-free calibration.
  - `bot.py` owns safe agent-facing actions, IK-prechecked `pick`/`place` macros, and the warm Unix-socket daemon (`serve`).
  - Higher layers (planners, missions, vision) never touch bytes, registers, `termios`, or ioctls.
- **Dual-use modules.** Every layer works both as an importable library and as a one-off CLI script for quick bench testing.
- **Keep loops pure; make side effects opt-in.** `run()` does no printing on its own — logging (`log_state`) is a separate helper a policy can call when desired.
- **Respect the bus.** Read contiguous registers in one transaction (8 bytes/servo for full telemetry at ~120 Hz), broadcast goals in a single `SYNC_WRITE`, and track torque state lazily so real-time loops don't waste round-trips.
- **Test at the wire boundary.** `fake_bus.py` speaks the actual binary protocol over a POSIX PTY (including hardware quirks like echo and duplicate status frames), so offline tests exercise the exact same code path as the real arm.
