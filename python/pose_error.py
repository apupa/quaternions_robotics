"""Reference implementations of the appendix of
"Pose Error in Robotics: A Geometric Tutorial with Complex Numbers,
Quaternions and Dual Quaternions".

The code below is identical to the Python listings of the appendix
(quaternion orientation error first, dual quaternion pose error second).
"""
import numpy as np

EPS_TOL = 1e-8


def quat_mul(a, b):
    """Hamilton product, scalar-first convention."""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def orientation_error(q, q_d):
    """Log-map orientation error, Algorithm 2.

    Returns theta_e in R^3, i.e. the axis of the shortest rotation
    from q to q_d scaled by its angle. It coincides in value with the angular
    velocity that, held for unit time, takes q to q_d along the SLERP.
    """
    q_e = quat_mul(q_d, quat_conj(q))

    # Shortest arc: enforce eta_e >= 0 (double cover of SO(3)).
    if q_e[0] < 0.0:
        q_e = -q_e

    eta_e, eps_e = q_e[0], q_e[1:]
    norm_eps = np.linalg.norm(eps_e)

    # Near-identity branch: the 1/norm_eps singularity is removable,
    # its floating-point evaluation is not.
    if norm_eps < EPS_TOL:
        return 2.0 * eps_e

    # atan2 is better conditioned than arccos as eta_e -> 1.
    return 2.0 * eps_e / norm_eps * np.arctan2(norm_eps, eta_e)


def control(q, q_d, kp=1.0):
    """Proportional law (Proposition 1), world-frame angular velocity."""
    return kp * orientation_error(q, q_d)


THETA_TOL = 1e-6


def pose_to_dq(p, q_r):
    """Build a unit dual quaternion from translation p and rotation q_r."""
    q_t = 0.5 * quat_mul(np.array([0.0, *p]), q_r)
    return q_r, q_t


def dq_mul(a, b):
    ar, at = a
    br, bt = b
    return (quat_mul(ar, br),
            quat_mul(ar, bt) + quat_mul(at, br))


def dq_conj(a):
    ar, at = a
    return quat_conj(ar), quat_conj(at)


def pose_error(dq, dq_d):
    """Dual log-map pose error, Algorithm 3.

    Returns (d_e, theta_e), which coincide in value with the linear
    and angular components of the constant twist that, held for unit
    time, takes dq to dq_d along the screw motion.
    In general d_e differs from the displacement p_e; the two
    coincide only when p_e is parallel to the screw axis, e.g. in
    the pure-translation limit.
    """
    q_er, q_et = dq_mul(dq_d, dq_conj(dq))

    # Shortest screw: enforce eta_er >= 0.
    if q_er[0] < 0.0:
        q_er, q_et = -q_er, -q_et

    eta_er, eps_er = q_er[0], q_er[1:]
    norm_eps = np.linalg.norm(eps_er)

    # Translation of the error transform. The scalar part is
    # identically zero because q_er . q_et = 0 for a valid pose.
    p_e = 2.0 * quat_mul(q_et, quat_conj(q_er))[1:]

    theta = 2.0 * np.arctan2(norm_eps, eta_er)

    # Pure-translation branch: cot(theta/2) diverges, ell undefined.
    if theta < THETA_TOL:
        return p_e, 2.0 * eps_er

    ell = eps_er / norm_eps
    h = float(p_e @ ell)
    # cot(theta/2) = eta_er / norm_eps avoids 1/tan(pi/2) at theta = pi.
    m = 0.5 * (np.cross(p_e, ell)
               + (p_e - h * ell) * (eta_er / norm_eps))

    d_e = theta * m + h * ell
    theta_e = theta * ell
    return d_e, theta_e


def tcp_velocity(dq, dq_d, kp=1.0):
    """Proportional law (Proposition 2), converted to the TCP velocity.

    Returns (v_tcp, omega) for a Jacobian that expects the linear
    velocity of the TCP, cf. the implementation notes on the frame of the twist.
    """
    d_e, theta_e = pose_error(dq, dq_d)
    p = 2.0 * quat_mul(dq[1], quat_conj(dq[0]))[1:]
    omega = kp * theta_e
    return kp * d_e + np.cross(omega, p), omega


def renormalise(dq):
    """Restore both unit constraints of the dual quaternion."""
    q_r, q_t = dq
    n = np.linalg.norm(q_r)
    q_t = (q_t - (q_r @ q_t) / n**2 * q_r) / n
    return q_r / n, q_t
