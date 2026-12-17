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
from typing import Tuple

import numpy as np

from arm_ibvs.kinematics import dls_pinv


def interaction_matrix(x: float, y: float, z: float) -> np.ndarray:
    z = max(z, 1e-3)
    return np.array([
        [-1 / z, 0, x / z, x * y, -(1 + x * x), y],
        [0, -1 / z, y / z, 1 + y * y, -x * y, -x],
        [0, 0, -1, -y * z, x * z, 0],
    ])


def ibvs_joint_velocity(
    s: np.ndarray, s_star: np.ndarray, j_cam: np.ndarray, gain: float,
    weights: Tuple[float, float, float] = (1.0, 1.0, 1.0), damping: float = 0.02,
    max_vel: float = 0.5,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return (q_dot, e). `j_cam` is 6xN in the optical frame."""
    e = s - s_star
    w = np.diag(weights)
    task = w @ interaction_matrix(*s) @ j_cam          # 3xN
    q_dot = -gain * dls_pinv(task, damping) @ (w @ e)
    peak = np.max(np.abs(q_dot)) if q_dot.size else 0.0
    if peak > max_vel:
        q_dot *= max_vel / peak                         # keep direction, limit speed
    return q_dot, e
