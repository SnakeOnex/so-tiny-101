#!/usr/bin/env python3
"""Zero-dependency Forward & Inverse Kinematics for the SO-101 5-DOF arm.

Frame `base_link` (meters): +X forward, +Y left, +Z up (base bottom z=0).
Targets use the 5 achievable DOF: (x, y, z) tip position + optional pitch/roll (deg).
"""
import math, sys

ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")

# Exact joint chain from lerobot/SO101/so101_new_calib.urdf: (joint, xyz_m, rpy_rad)
URDF_CHAIN = (
    ("shoulder_pan",  ( 0.0388353, -8.97657e-09,  0.0624),    ( 3.14159265,  0.0,        -3.14159265)),
    ("shoulder_lift", (-0.0303992, -0.0182778,   -0.0542),    (-1.57079633, -1.57079633,  0.0)),
    ("elbow_flex",    (-0.11257,   -0.028,        0.0),       ( 0.0,         0.0,         1.57079633)),
    ("wrist_flex",    (-0.1349,     0.0052,       0.0),       ( 0.0,         0.0,        -1.57079633)),
    ("wrist_roll",    ( 0.0,       -0.0611,       0.0181),    ( 1.57079633,  0.0486795,   3.14159265)),
    (None,            (-0.0079,    -0.000218121, -0.0981274), ( 0.0,         3.14159265,  0.0)),
)
URDF_LIMITS = {
    "shoulder_pan": (-110.0, 110.0), "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-96.8, 96.8), "wrist_flex": (-95.0, 95.0), "wrist_roll": (-157.2, 162.8),
}


def _tf(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp,     cp * sr,                cp * cr,                xyz[2]],
        [0.0,     0.0,                    0.0,                    1.0],
    ]


def _mmul(A, B):
    a0, a1, a2, b0, b1, b2 = A[0], A[1], A[2], B[0], B[1], B[2]
    return [
        [a0[0]*b0[0]+a0[1]*b1[0]+a0[2]*b2[0], a0[0]*b0[1]+a0[1]*b1[1]+a0[2]*b2[1],
         a0[0]*b0[2]+a0[1]*b1[2]+a0[2]*b2[2], a0[0]*b0[3]+a0[1]*b1[3]+a0[2]*b2[3]+a0[3]],
        [a1[0]*b0[0]+a1[1]*b1[0]+a1[2]*b2[0], a1[0]*b0[1]+a1[1]*b1[1]+a1[2]*b2[1],
         a1[0]*b0[2]+a1[1]*b1[2]+a1[2]*b2[2], a1[0]*b0[3]+a1[1]*b1[3]+a1[2]*b2[3]+a1[3]],
        [a2[0]*b0[0]+a2[1]*b1[0]+a2[2]*b2[0], a2[0]*b0[1]+a2[1]*b1[1]+a2[2]*b2[1],
         a2[0]*b0[2]+a2[1]*b1[2]+a2[2]*b2[2], a2[0]*b0[3]+a2[1]*b1[3]+a2[2]*b2[3]+a2[3]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _solve(A, b):
    """Gaussian elimination with partial pivoting for small dense A x = b."""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[piv] = M[piv], M[c]
        if abs(d := M[c][c]) < 1e-12:
            continue
        for r in range(c + 1, n):
            f = M[r][c] / d
            for k in range(c, n + 1):
                M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = 0.0 if abs(d := M[i][i]) < 1e-12 else (M[i][n] - sum(M[i][j] * x[j] for j in range(i + 1, n))) / d
    return x


_STATIC_TFS = [(name, _tf(xyz, rpy)) for name, xyz, rpy in URDF_CHAIN]


def fk(q: dict[str, float]) -> tuple[tuple[float, float, float], list[list[float]]]:
    """Forward kinematics: joint angles (deg) -> ((x, y, z) meters, 3x3 rotation R)."""
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for name, T_link in _STATIC_TFS:
        T = _mmul(T, T_link)
        if name is not None:
            c, s = math.cos(a := math.radians(q.get(name, 0.0))), math.sin(a)
            T = _mmul(T, [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    return (T[0][3], T[1][3], T[2][3]), [row[:3] for row in T[:3]]


def pose(q: dict[str, float]) -> dict[str, float]:
    """5-DOF tip pose: x, y, z (m) + pitch (0° horizontal, -90° down) & roll (deg)."""
    (x, y, z), R = fk(q)
    pan = math.radians(q.get("shoulder_pan", 0.0))
    pitch = math.degrees(math.atan2(R[2][2], R[0][2] * math.cos(pan) - R[1][2] * math.sin(pan)))
    return {"x": x, "y": y, "z": z, "pitch": pitch, "roll": q.get("wrist_roll", 0.0)}


def ik(
    target: tuple[float, float, float],
    q_init: dict[str, float] | None = None,
    *,
    pitch: float | None = None,
    roll: float | None = None,
    limits: dict[str, tuple[float, float]] | None = None,
    max_iter: int = 80,
    tol: float = 1e-4,
    damping: float = 0.02,
) -> dict[str, float]:
    """Damped Least Squares IK for (x, y, z) + optional pitch/roll; warm-starts from q_init."""
    tx, ty, tz = target
    bounds = [(limits or URDF_LIMITS)[j] for j in ARM_JOINTS]
    n_act, ang_scale, lam2 = (4 if roll is None else 5), 0.15, damping * damping

    def residual(qv):
        p = pose(dict(zip(ARM_JOINTS, qv)))
        err = [tx - p["x"], ty - p["y"], tz - p["z"]]
        if pitch is not None:
            err.append(math.radians((pitch - p["pitch"] + 180.0) % 360.0 - 180.0) * ang_scale)
        if roll is not None:
            err.append(math.radians((roll - qv[4] + 180.0) % 360.0 - 180.0) * ang_scale)
        return err

    def solve(seed):
        q = [max(lo, min(hi, v)) for v, (lo, hi) in zip(seed, bounds)]
        eps_rad, eps_deg = 1e-4, math.degrees(1e-4)
        for _ in range(max_iter):
            # 1. Task residual e(q)
            e = residual(q)
            if math.sqrt(sum(v * v for v in e)) < tol:
                break
            # 2. Finite-difference Jacobian J (m x n_act, meters/rad; locks wrist_roll if roll is None)
            m = len(e)
            J = [[0.0] * n_act for _ in range(m)]
            for j in range(n_act):
                qp = q[:]; qp[j] += eps_deg
                ep = residual(qp)
                for i in range(m):
                    J[i][j] = -(ep[i] - e[i]) / eps_rad
            # 3. DLS update: dq = J^T (J J^T + lambda^2 I)^-1 e
            JJt = [[sum(J[r][k] * J[c][k] for k in range(n_act)) + (lam2 if r == c else 0.0) for c in range(m)] for r in range(m)]
            u = _solve(JJt, e)
            dq = [math.degrees(sum(J[i][j] * u[i] for i in range(m))) for j in range(n_act)] + ([0.0] if n_act == 4 else [])
            # 4. Cap step (25 deg/iter) and clamp to joint limits
            s = min(1.0, 25.0 / max(abs(d) for d in dq)) if any(dq) else 1.0
            q = [max(lo, min(hi, q[j] + s * dq[j])) for j, (lo, hi) in enumerate(bounds)]
        fe = residual(q)
        return q, math.sqrt(sum(v * v for v in fe))

    # Warm-start: stay on current branch for smooth 50 Hz tracking
    if q_init is not None:
        return dict(zip(ARM_JOINTS, solve([q_init.get(j, 0.0) for j in ARM_JOINTS])[0]))

    # Cold-start: try geometric seeds (plus over-the-head pan when target is behind base)
    pan = math.degrees(math.atan2(-ty, tx - 0.0388353))
    pans = [pan] + ([((pan + 360.0) % 360.0) - 180.0] if abs(pan) > 90.0 else [])
    best_q, best_err = [0.0] * 5, float("inf")
    for p_seed in pans:
        for lift, elbow in ((0.0, 45.0), (-45.0, -30.0), (20.0, 20.0)):
            wf = 0.0 if pitch is None else (-pitch - lift - elbow)
            q_try, err_try = solve([p_seed, lift, elbow, wf, 0.0 if roll is None else roll])
            if err_try < best_err:
                best_q, best_err = q_try, err_try
                if best_err < tol:
                    return dict(zip(ARM_JOINTS, best_q))
    return dict(zip(ARM_JOINTS, best_q))


def ik_check(
    target: tuple[float, float, float],
    q_init: dict[str, float] | None = None,
    *,
    pitch: float | None = None,
    roll: float | None = None,
    limits: dict[str, tuple[float, float]] | None = None,
    max_pos_err_mm: float = 5.0,
    max_pitch_err_deg: float = 2.0,
    **ik_kwargs,
) -> dict:
    """Solve IK and return reachability diagnostics: ok, q, pos_err_mm, pitch_err_deg, clipped."""
    lim = limits or URDF_LIMITS
    q = ik(target, q_init, pitch=pitch, roll=roll, limits=lim, **ik_kwargs)
    p = pose(q)
    pos_err_mm = math.dist(target, (p["x"], p["y"], p["z"])) * 1000.0
    pitch_err_deg = None if pitch is None else abs((pitch - p["pitch"] + 180.0) % 360.0 - 180.0)
    clipped = [j for j in ARM_JOINTS if q[j] <= lim[j][0] + 0.05 or q[j] >= lim[j][1] - 0.05]
    ok = pos_err_mm <= max_pos_err_mm and (pitch_err_deg is None or pitch_err_deg <= max_pitch_err_deg)
    return {"ok": ok, "q": q, "pos_err_mm": pos_err_mm, "pitch_err_deg": pitch_err_deg, "clipped": clipped}


def top_down(
    x: float, y: float, z: float, yaw: float = 0.0,
    q_init: dict[str, float] | None = None, *, limits: dict[str, tuple[float, float]] | None = None, **ik_kwargs,
) -> dict:
    """Top-down IK (pitch=-90°) with world-frame yaw (deg); cancels shoulder_pan/wrist_roll coupling."""
    roll = ((math.degrees(math.atan2(-y, x - 0.0388353)) + yaw + 180.0) % 360.0) - 180.0
    return ik_check((x, y, z), q_init, pitch=-90.0, roll=roll, limits=limits, **ik_kwargs)


if __name__ == "__main__":
    cmd, *args = sys.argv[1:] or ["fk"]
    if cmd == "fk":
        from so101 import SO101
        with SO101() as arm:
            q = arm.read()
        p = pose(q)
        print("Joints:", "  ".join(f"{j}={q[j]:+6.1f}°" for j in ARM_JOINTS))
        print(f"Tip:    x={p['x']*1000:+6.1f} mm  y={p['y']*1000:+6.1f} mm  z={p['z']*1000:+6.1f} mm  pitch={p['pitch']:+6.1f}°  roll={p['roll']:+6.1f}°")
    elif cmd in ("ik", "goto") and len(args) >= 3:
        target = tuple(map(float, args[:3]))
        pitch = float(args[3]) if len(args) >= 4 else None
        roll = float(args[4]) if len(args) >= 5 else None
        if cmd == "goto":
            from so101 import SO101
            from control import move_to
            with SO101() as arm:
                q0, lim = arm.read(), arm.limits()
                res = ik_check(target, q0, pitch=pitch, roll=roll, limits=lim)
                if not res["ok"]:
                    res = ik_check(target, pitch=pitch, roll=(q0["wrist_roll"] if roll is None else roll), limits=lim)
                print(f"ok={res['ok']}  err={res['pos_err_mm']:.2f} mm" + (f"  pitch_err={res['pitch_err_deg']:.2f}°" if pitch is not None else "") + (f"  clipped={res['clipped']}" if res["clipped"] else ""))
                print("Solved:", "  ".join(f"{j}={res['q'][j]:+6.1f}°" for j in ARM_JOINTS))
                if not res["ok"]:
                    sys.exit("Target unreachable — refusing to move.")
                move_to(arm, res["q"], duration=2.0)
        else:
            res = ik_check(target, pitch=pitch, roll=roll)
            p = pose(res["q"])
            print("Solved:", "  ".join(f"{j}={res['q'][j]:+6.1f}°" for j in ARM_JOINTS))
            print(f"Check:  ok={res['ok']}  x={p['x']*1000:+6.1f} mm  y={p['y']*1000:+6.1f} mm  z={p['z']*1000:+6.1f} mm  pitch={p['pitch']:+6.1f}°  err={res['pos_err_mm']:.2f} mm" + (f"  clipped={res['clipped']}" if res["clipped"] else ""))
    else:
        sys.exit("Usage: kinematics.py [fk | ik X Y Z [PITCH] [ROLL] | goto X Y Z [PITCH] [ROLL]]")
