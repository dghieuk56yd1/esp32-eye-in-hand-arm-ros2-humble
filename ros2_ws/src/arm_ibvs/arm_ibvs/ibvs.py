"""Image-Based Visual Servoing for a point feature + depth (Chaumette & Hutchinson 2006).

Features  s = [x, y, Z]  (x, y normalized image coords, Z depth along optical axis)
Error     e = s - s*
Camera twist v_c = (v, w) in the optical frame:
  x_dot = L_x v_c,  with
  L_x = [[-1/Z,  0,   x/Z,  x*y,    -(1+x^2),  y],
         [ 0,  -1/Z,  y/Z,  1+y^2,  -x*y,     -x],
         [ 0,    0,   -1,   -y*Z,    x*Z,      0]]
Joint law (eye-in-hand, 5-DOF => least squares):
  q_dot = -lambda * (W L J_c)^+ W e
J_c = camera Jacobian expressed in the optical frame. W selects which features are servoed
(W_z = 0 while aligning, 1 while approaching).
"""
from typing import Optional, Sequence, Tuple

import numpy as np

from arm_ibvs.kinematics import dls_pinv


def interaction_matrix(x: float, y: float, z: float) -> np.ndarray:
    z = max(z, 1e-3)
    return np.array([
        [-1 / z, 0, x / z, x * y, -(1 + x * x), y],
        [0, -1 / z, y / z, 1 + y * y, -x * y, -x],
        [0, 0, -1, -y * z, x * z, 0],
    ])


def avoid_limits(solve, n: int, q: Optional[Sequence[float]] = None,
                 lower: Optional[Sequence[float]] = None, upper: Optional[Sequence[float]] = None,
                 margin: float = 0.08) -> np.ndarray:
    """Run `solve(mask)` (mask = usable joints, returns q_dot) and drop every joint that is within
    `margin` of a limit and would move further into it, so MoveIt Servo never halts the whole arm;
    the remaining joints take over the task."""
    mask = np.ones(n, dtype=bool)
    q_dot = solve(mask)
    if q is None or lower is None or upper is None:
        return q_dot
    q, lo, hi = (np.asarray(v, dtype=float) for v in (q, lower, upper))
    for _ in range(n):
        bad = mask & (((q > hi - margin) & (q_dot > 0)) | ((q < lo + margin) & (q_dot < 0)))
        if not bad.any():
            break
        mask &= ~bad
        q_dot = solve(mask)
    return q_dot


def ibvs_joint_velocity(
    s: np.ndarray, s_star: np.ndarray, j_cam: np.ndarray, gain: float,
    weights: Tuple[float, float, float] = (1.0, 1.0, 1.0), damping: float = 0.02,
    max_vel: float = 0.5, q=None, lower=None, upper=None, margin: float = 0.08,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return (q_dot, e). `j_cam` is 6xN in the optical frame. With q/lower/upper, joints at a
    limit are left out (see avoid_limits)."""
    e = s - s_star
    w = np.diag(weights)
    task = w @ interaction_matrix(*s) @ j_cam          # 3xN

    def solve(mask):
        out = np.zeros(j_cam.shape[1])
        if mask.any():
            out[mask] = -gain * dls_pinv(task[:, mask], damping) @ (w @ e)
        return out

    q_dot = avoid_limits(solve, j_cam.shape[1], q, lower, upper, margin)
    peak = np.max(np.abs(q_dot)) if q_dot.size else 0.0
    if peak > max_vel:
        q_dot *= max_vel / peak                         # keep direction, limit speed
    return q_dot, e


def line_velocity(jac: np.ndarray, pos: np.ndarray, tool_z: np.ndarray, start: np.ndarray,
                  direction: np.ndarray, hold_z: np.ndarray, speed: float, pitch_col: int,
                  damping: float = 0.03, k: float = 1.0, max_vel: float = 0.4,
                  q=None, lower=None, upper=None, margin: float = 0.04) -> np.ndarray:
    """Joint velocity that moves the tool along the line start + s * direction while the tool
    axis keeps pointing along `hold_z`. All vectors and the 6xN `jac` are in the base frame.
    `pitch_col` is a joint whose axis is normal to the arm plane (shoulder)."""
    off = pos - start
    side = off - direction * (off @ direction)               # sideways drift from the line
    axis = jac[3:, pitch_col] / np.linalg.norm(jac[3:, pitch_col])
    scale = 0.1                                              # m per rad: weight of the pitch row
    task = np.vstack([jac[:3], scale * (axis @ jac[3:])[None, :]])
    want = np.append(speed * direction - k * side, scale * k * (axis @ np.cross(tool_z, hold_z)))

    def solve(mask):
        out = np.zeros(jac.shape[1])
        if mask.any():
            out[mask] = dls_pinv(task[:, mask], damping) @ want
        return out

    qd = avoid_limits(solve, jac.shape[1], q, lower, upper, margin)
    peak = np.max(np.abs(qd))
    return qd * max_vel / peak if peak > max_vel else qd


def parse_objects(rows: Sequence[str]) -> dict:
    """["bottle height=0.02 grip=57", ...] -> {"bottle": {"height": 0.02, "grip": 57.0}, ...}"""
    known = ("height", "grip", "min_z", "back", "right")
    out = {}
    for row in rows:
        if "=" not in row:
            continue
        words = row.split()
        i = next(k for k, w in enumerate(words) if "=" in w)     # class names may have spaces
        vals = {}
        for w in words[i:]:
            key, _, val = w.partition("=")
            if key not in known:
                raise ValueError(f"objects: unknown setting '{key}' in '{row}' (use {', '.join(known)})")
            vals[key] = float(val)
        out[" ".join(words[:i])] = vals
    return out
