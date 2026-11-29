#!/usr/bin/env python3
"""Minimal zero-dependency Forward & Inverse Kinematics for the SO-101 5-DOF arm.

Coordinate frame (`base_link`, right-handed, meters):
    +X = forward (direction the arm faces at shoulder_pan = 0)
    +Y = left
    +Z = up (base bottom at z = 0; shoulder pivot at z ≈ 0.117 m)

End-effector frame (`gripper_frame_link`):
    Origin = pinch center between the gripper jaws.
    +Z_ee  = gripper pointing axis (horizontal forward at zero pose).

Because the SO-101 has 5 arm joints (pan, lift, elbow, wrist_flex, wrist_roll),
targets are naturally specified in the 5 achievable degrees of freedom:
    (x, y, z)  — 3D tip position in meters
    pitch      — vertical approach angle in degrees (0° = horizontal, -90° = straight down)
    roll       — jaw twist around the gripper axis in degrees (wrist_roll)
"""
import math, sys

ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")

# Exact kinematic chain from lerobot/SO101/so101_new_calib.urdf:
# (joint_name_or_None, (x, y, z) in meters, (roll, pitch, yaw) in radians)
URDF_CHAIN = (
    ("shoulder_pan",  ( 0.0388353, -8.97657e-09,  0.0624),     ( 3.14159265,  0.0,        -3.14159265)),
    ("shoulder_lift", (-0.0303992, -0.0182778,   -0.0542),     (-1.57079633, -1.57079633,  0.0)),
    ("elbow_flex",    (-0.11257,   -0.028,        0.0),        ( 0.0,         0.0,         1.57079633)),
    ("wrist_flex",    (-0.1349,     0.0052,       0.0),        ( 0.0,         0.0,        -1.57079633)),
    ("wrist_roll",    ( 0.0,       -0.0611,       0.0181),     ( 1.57079633,  0.0486795,   3.14159265)),
    (None,            (-0.0079,    -0.000218121, -0.0981274),  ( 0.0,         3.14159265,  0.0)),
)

# Default URDF joint bounds in degrees (pass arm.limits() on real hardware)
URDF_LIMITS = {
    "shoulder_pan":  (-110.0, 110.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex":    ( -96.8,  96.8),
    "wrist_flex":    ( -95.0,  95.0),
    "wrist_roll":    (-157.2, 162.8),
}


# --- Tiny stdlib 4x4 / linear-algebra helpers --------------------------------

def _tf(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> list[list[float]]:
    """Build 4x4 homogeneous transform from URDF xyz and fixed-axis rpy (Rz @ Ry @ Rx)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp,     cp * sr,                cp * cr,                xyz[2]],
        [0.0,     0.0,                    0.0,                    1.0],
    ]


def _mmul(A: list[list[float]], B: list[list[float]]) -> list[list[float]]:
    a0, a1, a2 = A[0], A[1], A[2]
    b0, b1, b2 = B[0], B[1], B[2]
    return [
        [a0[0]*b0[0]+a0[1]*b1[0]+a0[2]*b2[0], a0[0]*b0[1]+a0[1]*b1[1]+a0[2]*b2[1],
         a0[0]*b0[2]+a0[1]*b1[2]+a0[2]*b2[2], a0[0]*b0[3]+a0[1]*b1[3]+a0[2]*b2[3]+a0[3]],
        [a1[0]*b0[0]+a1[1]*b1[0]+a1[2]*b2[0], a1[0]*b0[1]+a1[1]*b1[1]+a1[2]*b2[1],
         a1[0]*b0[2]+a1[1]*b1[2]+a1[2]*b2[2], a1[0]*b0[3]+a1[1]*b1[3]+a1[2]*b2[3]+a1[3]],
        [a2[0]*b0[0]+a2[1]*b1[0]+a2[2]*b2[0], a2[0]*b0[1]+a2[1]*b1[1]+a2[2]*b2[1],
         a2[0]*b0[2]+a2[1]*b1[2]+a2[2]*b2[2], a2[0]*b0[3]+a2[1]*b1[3]+a2[2]*b2[3]+a2[3]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _solve_linear(A: list[list[float]], b: list[float]) -> list[float]:
    """Solve small dense system A x = b via Gaussian elimination with partial pivoting."""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        d = M[col][col]
        if abs(d) < 1e-12:
            continue
        for r in range(col + 1, n):
            f = M[r][col] / d
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        d = M[i][i]
        x[i] = 0.0 if abs(d) < 1e-12 else (M[i][n] - sum(M[i][j] * x[j] for j in range(i + 1, n))) / d
    return x


# Precompute static link transforms once at import time
_STATIC_TFS = [(name, _tf(xyz, rpy)) for name, xyz, rpy in URDF_CHAIN]


# --- Public Kinematics API ---------------------------------------------------

def fk(q: dict[str, float]) -> tuple[tuple[float, float, float], list[list[float]]]:
    """Forward kinematics: joint angles (deg) -> ((x, y, z) in meters, 3x3 rotation R).

    Column 2 of R (`[R[0][2], R[1][2], R[2][2]]`) is the unit vector the gripper points along.
    """
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for name, T_link in _STATIC_TFS:
        T = _mmul(T, T_link)
        if name is not None:
            a = math.radians(q.get(name, 0.0))
            c, s = math.cos(a), math.sin(a)
            T = _mmul(T, [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    xyz = (T[0][3], T[1][3], T[2][3])
    R = [row[:3] for row in T[:3]]
    return xyz, R


def pose(q: dict[str, float]) -> dict[str, float]:
    """Human-readable 5-DOF end-effector pose: x, y, z (meters), pitch & roll (degrees).

    pitch = 0° means horizontal forward in the arm plane; -90° means pointing straight down.
    """
    (x, y, z), R = fk(q)
    # Project gripper pointing vector (+Z_ee = column 2 of R) onto the arm's vertical plane
    pan = math.radians(q.get("shoulder_pan", 0.0))
    z_radial = R[0][2] * math.cos(pan) - R[1][2] * math.sin(pan)
    pitch = math.degrees(math.atan2(R[2][2], z_radial))
    return {"x": x, "y": y, "z": z, "pitch": pitch, "roll": q.get("wrist_roll", 0.0)}


def _dls_solve(
    target: tuple[float, float, float],
    q_start: list[float],
    pitch: float | None,
    roll: float | None,
    bounds: list[tuple[float, float]],
    max_iter: int,
    tol: float,
    damping: float,
) -> tuple[list[float], float]:
    """Run Damped Least Squares iterations from a single starting guess (all angles in rad internally)."""
    tx, ty, tz = target
    ang_scale = 0.15  # weight: 1 rad orientation error ≈ 0.15 m position error
    q = [max(lo, min(hi, v)) for v, (lo, hi) in zip(q_start, bounds)]

    def residual(qv: list[float]) -> list[float]:
        p = pose(dict(zip(ARM_JOINTS, qv)))
        err = [tx - p["x"], ty - p["y"], tz - p["z"]]
        if pitch is not None:
            dp = (pitch - p["pitch"] + 180.0) % 360.0 - 180.0
            err.append(math.radians(dp) * ang_scale)
        if roll is not None:
            dr = (roll - qv[4] + 180.0) % 360.0 - 180.0
            err.append(math.radians(dr) * ang_scale)
        return err

    for _ in range(max_iter):
        # 1. Measure current task error e(q)
        e = residual(q)
        norm = math.sqrt(sum(v * v for v in e))
        if norm < tol:
            break

        # 2. Build m x n_act Jacobian J in meters/radian (lock wrist_roll when roll is None)
        m, n_act, eps_rad = len(e), (4 if roll is None else 5), 1e-4
        eps_deg = math.degrees(eps_rad)
        J = [[0.0] * n_act for _ in range(m)]
        for j in range(n_act):
            qp = q[:]
            qp[j] += eps_deg
            ep = residual(qp)
            # residual = target - current => d(current)/dq_rad = -(ep - e) / eps_rad
            for i in range(m):
                J[i][j] = -(ep[i] - e[i]) / eps_rad

        # 3. Damped Least Squares step (in radians): dq = J^T (J J^T + lambda^2 I)^-1 e
        lam2 = damping * damping
        JJt = [
            [sum(J[r][k] * J[c][k] for k in range(n_act)) + (lam2 if r == c else 0.0) for c in range(m)]
            for r in range(m)
        ]
        u = _solve_linear(JJt, e)
        dq_deg = [math.degrees(sum(J[i][j] * u[i] for i in range(m))) for j in range(n_act)] + ([0.0] if n_act == 4 else [])

        # 4. Cap max joint step per iteration (25 deg) and clamp to calibrated joint limits
        max_dq = max(abs(d) for d in dq_deg)
        scale = min(1.0, 25.0 / max_dq) if max_dq > 0 else 1.0
        q = [max(lo, min(hi, q[j] + scale * dq_deg[j])) for j, (lo, hi) in enumerate(bounds)]

    final_e = residual(q)
    return q, math.sqrt(sum(v * v for v in final_e))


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
    """Inverse kinematics for the SO-101 arm using Damped Least Squares.

    Args:
        target:   Desired (x, y, z) gripper tip position in meters (base_link frame).
        q_init:   Starting joint dict in degrees (warm-start from arm.read() for smooth motion).
        pitch:    Optional gripper pitch in degrees (0° = horizontal, -90° = straight down).
        roll:     Optional wrist_roll angle in degrees.
        limits:   Joint bounds {joint: (lo, hi)} in degrees (pass arm.limits() on hardware).
        max_iter: Maximum DLS iterations.
        tol:      Convergence threshold in meters (default 0.1 mm).
        damping:  Damping factor lambda for singularity robustness.

    Returns:
        Dict of 5 solved arm joint angles in degrees, clamped to `limits`.
    """
    lim = limits or URDF_LIMITS
    bounds = [lim[j] for j in ARM_JOINTS]

    # Step 1: Warm-start from current pose (keeps 50 Hz tracking continuous, avoids sudden flips)
    if q_init is not None:
        seed0 = [q_init.get(j, 0.0) for j in ARM_JOINTS]
        best_q, _ = _dls_solve(target, seed0, pitch, roll, bounds, max_iter, tol, damping)
        return dict(zip(ARM_JOINTS, best_q))

    # Step 2 (cold start only): Try geometric seeds (forward pan, plus over-the-head pan if behind base)
    tx, ty, _ = target
    pan = math.degrees(math.atan2(-ty, tx - 0.0388353))
    pans = [pan] + ([((pan + 180.0 + 180.0) % 360.0) - 180.0] if abs(pan) > 90.0 else [])
    wr = 0.0 if roll is None else roll
    best_q, best_err = [0.0] * 5, float("inf")
    for p_seed in pans:
        for lift, elbow in ((0.0, 45.0), (-45.0, -30.0), (20.0, 20.0)):
            wf = 0.0 if pitch is None else (-pitch - lift - elbow)
            q_try, err_try = _dls_solve(target, [p_seed, lift, elbow, wf, wr], pitch, roll, bounds, max_iter, tol, damping)
            if err_try < best_err:
                best_q, best_err = q_try, err_try
                if best_err < tol:
                    return dict(zip(ARM_JOINTS, best_q))
    return dict(zip(ARM_JOINTS, best_q))


# --- CLI for quick FK inspection & IK testing --------------------------------

def _cli() -> None:
    cmd, *args = sys.argv[1:] or ["fk"]
    if cmd == "fk":
        from so101 import SO101
        with SO101() as arm:
            q = arm.read()
        p = pose(q)
        print("Joints:", "  ".join(f"{j}={q[j]:+6.1f}°" for j in ARM_JOINTS))
        print(f"Tip:    x={p['x']*1000:+6.1f} mm   y={p['y']*1000:+6.1f} mm   z={p['z']*1000:+6.1f} mm")
        print(f"Angle:  pitch={p['pitch']:+6.1f}°   roll={p['roll']:+6.1f}°")
    elif cmd in ("ik", "goto") and len(args) >= 3:
        target = tuple(map(float, args[:3]))
        pitch = float(args[3]) if len(args) >= 4 else None
        roll = float(args[4]) if len(args) >= 5 else None
        q0, lim = None, None
        if cmd == "goto":
            from so101 import SO101
            from control import move_to
            with SO101() as arm:
                q0, lim = arm.read(), arm.limits()
                sol = ik(target, q0, pitch=pitch, roll=roll, limits=lim)
                p = pose(sol)
                if math.dist(target, (p["x"], p["y"], p["z"])) > 2e-3:
                    sol = ik(target, pitch=pitch, roll=(q0["wrist_roll"] if roll is None else roll), limits=lim)
                    p = pose(sol)
                err_mm = math.dist(target, (p["x"], p["y"], p["z"])) * 1000
                print(f"Target: ({target[0]*1000:+.1f}, {target[1]*1000:+.1f}, {target[2]*1000:+.1f}) mm  err={err_mm:.2f} mm")
                print("Solved:", "  ".join(f"{j}={sol[j]:+6.1f}°" for j in ARM_JOINTS))
                move_to(arm, sol, duration=2.0)
        else:
            sol = ik(target, pitch=pitch, roll=roll)
            p = pose(sol)
            err_mm = math.dist(target, (p["x"], p["y"], p["z"])) * 1000
            print("Solved:", "  ".join(f"{j}={sol[j]:+6.1f}°" for j in ARM_JOINTS))
            print(f"Check:  x={p['x']*1000:+6.1f} mm   y={p['y']*1000:+6.1f} mm   z={p['z']*1000:+6.1f} mm   "
                  f"pitch={p['pitch']:+6.1f}°   err={err_mm:.2f} mm")
    else:
        sys.exit("Usage: kinematics.py [fk | ik X Y Z [PITCH] [ROLL] | goto X Y Z [PITCH] [ROLL]]  (X Y Z in meters)")


if __name__ == "__main__":
    _cli()
