"""Closed-loop simulation: the IBVS law must centre the target and reach the grasp depth."""
import numpy as np

from arm_ibvs.ibvs import ibvs_joint_velocity
from arm_ibvs.kinematics import Chain, project

URDF = """
<robot name="t">
  <link name="base_link"/><link name="l1"/><link name="l2"/><link name="l3"/>
  <link name="l4"/><link name="l5"/><link name="cam"/><link name="opt"/>
  <joint name="joint1" type="revolute"><parent link="base_link"/><child link="l1"/>
    <origin xyz="0 0 0.07"/><axis xyz="0 0 1"/></joint>
  <joint name="joint2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.03"/><axis xyz="0 1 0"/></joint>
  <joint name="joint3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0 0 0.12"/><axis xyz="0 1 0"/></joint>
  <joint name="joint4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="0 0 0.12"/><axis xyz="0 1 0"/></joint>
  <joint name="joint5" type="revolute"><parent link="l4"/><child link="l5"/>
    <origin xyz="0 0 0.05"/><axis xyz="0 0 1"/></joint>
  <joint name="camj" type="fixed"><parent link="l5"/><child link="cam"/>
    <origin xyz="0.04 0 0.02" rpy="0 -1.5707963 0"/></joint>
  <joint name="optj" type="fixed"><parent link="cam"/><child link="opt"/>
    <origin rpy="-1.5707963 0 -1.5707963"/></joint>
</robot>
"""
NAMES = ["joint1", "joint2", "joint3", "joint4"]  # joint5 locked


def _features(chain, q, p_world):
    t = chain.fk(q)
    p_cam = t[:3, :3].T @ (p_world - t[:3, 3])
    xy = project(p_cam)
    return np.array([xy[0], xy[1], p_cam[2]])


def test_optical_axis_is_tool_z():
    chain = Chain(URDF, "base_link", "opt")
    t = chain.fk({})
    # arm straight up: camera looks up (+z of base)
    assert np.allclose(t[:3, 2], [0, 0, 1], atol=1e-6)


def test_jacobian_matches_finite_motion():
    chain = Chain(URDF, "base_link", "opt")
    q = {"joint1": 0.2, "joint2": 0.4, "joint3": 0.7, "joint4": 1.0}
    j = chain.jacobian(q, NAMES, frame="base")
    dq = np.array([0.001, -0.002, 0.001, 0.0005])
    q2 = {n: q[n] + d for n, d in zip(NAMES, dq)}
    dp = chain.fk(q2)[:3, 3] - chain.fk(q)[:3, 3]
    assert np.allclose(j[:3] @ dq, dp, atol=1e-5)


def test_ibvs_converges():
    chain = Chain(URDF, "base_link", "opt")
    q = {"joint1": 0.0, "joint2": 0.35, "joint3": 0.9, "joint4": 1.2, "joint5": 0.0}
    t = chain.fk(q)
    # object on the table, offset from where the camera points
    ray = t[:3, 2]
    s = (0.0 - t[2, 3]) / ray[2]
    p_world = t[:3, 3] + s * ray + np.array([0.04, 0.05, 0.0])
    p_world[2] = 0.0

    s_star = np.array([0.0, 0.0, 0.08])
    dt = 0.03
    e = None
    for _ in range(600):
        feat = _features(chain, q, p_world)
        jc = chain.jacobian(q, NAMES, frame="tip")
        qd, e = ibvs_joint_velocity(feat, s_star, jc, gain=1.0, max_vel=1.0)
        for n, v in zip(NAMES, qd):
            q[n] += v * dt
    assert abs(e[0]) < 0.01 and abs(e[1]) < 0.01, e
    assert abs(e[2]) < 0.005, e


def test_joint_at_limit_is_left_out():
    from arm_ibvs.ibvs import avoid_limits

    def solve(mask):          # pretend every usable joint wants +0.3 rad/s
        return np.where(mask, 0.3, 0.0)

    qd = avoid_limits(solve, 3, q=[0.0, 1.19, 0.0], lower=[-1, -1, -1], upper=[1.22, 1.22, 1.22])
    assert qd[1] == 0.0 and qd[0] > 0 and qd[2] > 0
    # moving away from the limit is allowed
    qd = avoid_limits(lambda m: np.where(m, -0.3, 0.0), 3, [0, 1.19, 0], [-1] * 3, [1.22] * 3)
    assert qd[1] < 0


def test_line_covers_distance_even_when_the_arm_is_slow():
    from arm_ibvs.ibvs import line_velocity
    chain = Chain(URDF, "base_link", "l5")
    for rate in (1.0, 0.2):              # 0.2: joints move at 20 % of the commanded speed
        q = {"joint1": 0.0, "joint2": 0.35, "joint3": 0.9, "joint4": 1.2, "joint5": 0.0}
        t0 = chain.fk(q)
        start, z0 = t0[:3, 3], t0[:3, 2]
        for _ in range(3000):
            t = chain.fk(q)
            if (t[:3, 3] - start) @ z0 > 0.047:
                break
            qd = line_velocity(chain.jacobian(q, NAMES, "base"), t[:3, 3], t[:3, 2],
                               start, z0, z0, 0.03, pitch_col=1)
            for n, v in zip(NAMES, qd):
                q[n] += v * rate / 30.0
        t = chain.fk(q)
        assert np.linalg.norm(t[:3, 3] - (start + 0.047 * z0)) < 0.003
        assert t[:3, 2] @ z0 > np.cos(np.radians(3))


def test_object_table():
    import pytest
    from arm_ibvs.ibvs import parse_objects
    t = parse_objects(["bottle height=0.02 grip=57", "sports ball height=0.03", ""])
    assert t == {"bottle": {"height": 0.02, "grip": 57.0}, "sports ball": {"height": 0.03}}
    with pytest.raises(ValueError):
        parse_objects(["orange hieght=0.03"])
