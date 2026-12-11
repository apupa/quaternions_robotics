"""Checks of the Python listings. Run with `pytest` or `python tests/test_python.py`.

Each error is checked against its definition: the rotation vector theta_e,
or the spatial twist (d_e, theta_e), held for unit time, must take the
current orientation or pose to the desired one.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
from pose_error import (dq_conj, dq_mul, orientation_error, pose_error,  # noqa: E402
                        pose_to_dq, quat_conj, quat_mul, renormalise,
                        tcp_velocity)

RNG = np.random.default_rng(0)
N = 2000
TOL = 1e-10


def hat(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def so3_exp(w):
    """Rodrigues formula."""
    t = np.linalg.norm(w)
    if t < 1e-12:
        return np.eye(3) + hat(w)
    K = hat(w / t)
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


def se3_exp(v, w):
    """Exponential of the spatial twist (v, w), as a 4x4 transform."""
    t = np.linalg.norm(w)
    K = hat(w)
    if t < 1e-12:
        V = np.eye(3) + 0.5 * K
    else:
        V = (np.eye(3) + (1 - np.cos(t)) / t**2 * K
             + (t - np.sin(t)) / t**3 * K @ K)
    T = np.eye(4)
    T[:3, :3] = so3_exp(w)
    T[:3, 3] = V @ v
    return T


def transform(p, q):
    T = np.eye(4)
    T[:3, :3] = rot(q)
    T[:3, 3] = p
    return T


def rand_quat():
    q = RNG.normal(size=4)
    return q / np.linalg.norm(q)


def quat_from_axis_angle(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.array([np.cos(angle / 2), *(np.sin(angle / 2) * axis)])


def test_orientation_error_random():
    for _ in range(N):
        q, q_d = rand_quat(), rand_quat()
        th = orientation_error(q, q_d)
        assert np.linalg.norm(th) <= np.pi + 1e-12
        assert np.allclose(so3_exp(th) @ rot(q), rot(q_d), atol=TOL)


def test_orientation_error_sign_and_identity():
    q = rand_quat()
    assert np.allclose(orientation_error(q, -q), 0.0)
    assert np.allclose(orientation_error(q, q), 0.0)
    # Near-identity branch.
    q_d = quat_mul(quat_from_axis_angle([1, 2, 3], 1e-9), q)
    th = orientation_error(q, q_d)
    assert np.allclose(th, 1e-9 * np.array([1, 2, 3]) / np.sqrt(14), atol=1e-20)


def test_orientation_error_half_turn():
    q = rand_quat()
    q_d = quat_mul(quat_from_axis_angle([0, 0, 1], np.pi), q)
    th = orientation_error(q, q_d)
    assert np.isclose(np.linalg.norm(th), np.pi)
    assert np.allclose(so3_exp(th) @ rot(q), rot(q_d), atol=TOL)


def test_pose_error_random():
    for _ in range(N):
        p, p_d = RNG.normal(size=3), RNG.normal(size=3)
        q, q_d = rand_quat(), rand_quat()
        d_e, th = pose_error(pose_to_dq(p, q), pose_to_dq(p_d, q_d))
        assert np.allclose(se3_exp(d_e, th) @ transform(p, q),
                           transform(p_d, q_d), atol=TOL)


def test_pose_error_pure_translation():
    q = rand_quat()
    p, p_d = RNG.normal(size=3), RNG.normal(size=3)
    d_e, th = pose_error(pose_to_dq(p, q), pose_to_dq(p_d, q))
    assert np.allclose(th, 0.0)
    assert np.allclose(d_e, p_d - p)


def test_pose_error_half_turn():
    p, p_d = RNG.normal(size=3), RNG.normal(size=3)
    q = rand_quat()
    q_d = quat_mul(quat_from_axis_angle([1, -1, 2], np.pi), q)
    d_e, th = pose_error(pose_to_dq(p, q), pose_to_dq(p_d, q_d))
    assert np.allclose(se3_exp(d_e, th) @ transform(p, q),
                       transform(p_d, q_d), atol=TOL)


def test_tcp_velocity():
    p, p_d = RNG.normal(size=3), RNG.normal(size=3)
    q, q_d = rand_quat(), rand_quat()
    dq, dq_d = pose_to_dq(p, q), pose_to_dq(p_d, q_d)
    d_e, th = pose_error(dq, dq_d)
    v, w = tcp_velocity(dq, dq_d, kp=2.0)
    assert np.allclose(w, 2.0 * th)
    assert np.allclose(v, 2.0 * (d_e + np.cross(th, p)))


def test_renormalise():
    dq = pose_to_dq(RNG.normal(size=3), rand_quat())
    noisy = (1.01 * dq[0] + 1e-3 * RNG.normal(size=4),
             dq[1] + 1e-3 * RNG.normal(size=4))
    q_r, q_t = renormalise(noisy)
    assert np.isclose(np.linalg.norm(q_r), 1.0)
    assert np.isclose(q_r @ q_t, 0.0, atol=1e-15)
    one = dq_mul((q_r, q_t), dq_conj((q_r, q_t)))
    assert np.allclose(one[0], [1, 0, 0, 0]) and np.allclose(one[1], 0.0)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} tests passed")
