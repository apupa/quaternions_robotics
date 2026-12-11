#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <utility>

// Unit dual quaternion q_r + eps q_t, both parts scalar-first.
struct DualQuat {
  Eigen::Quaterniond r, t;
};

// Build a unit dual quaternion from translation p and rotation q_r.
inline DualQuat poseToDq(const Eigen::Vector3d& p,
                         const Eigen::Quaterniond& q_r)
{
  Eigen::Quaterniond q_t = Eigen::Quaterniond(0.0, p.x(), p.y(), p.z()) * q_r;
  q_t.coeffs() *= 0.5;
  return {q_r, q_t};
}

inline DualQuat dqMul(const DualQuat& a, const DualQuat& b)
{
  Eigen::Quaterniond t;
  t.coeffs() = (a.r * b.t).coeffs() + (a.t * b.r).coeffs();
  return {a.r * b.r, t};
}

inline DualQuat dqConj(const DualQuat& a)
{
  return {a.r.conjugate(), a.t.conjugate()};
}

// Dual log-map pose error, Algorithm 3. Returns (d_e, theta_e), which
// coincide in value with the linear and angular components of the
// constant spatial twist that, held for unit time, takes dq to dq_d.
inline std::pair<Eigen::Vector3d, Eigen::Vector3d>
poseError(const DualQuat& dq, const DualQuat& dq_d)
{
  constexpr double kThetaTol = 1e-6;

  DualQuat e = dqMul(dq_d, dqConj(dq));

  // Shortest screw: enforce eta_er >= 0.
  if (e.r.w() < 0.0) {
    e.r.coeffs() = -e.r.coeffs();
    e.t.coeffs() = -e.t.coeffs();
  }

  const Eigen::Vector3d eps_er = e.r.vec();
  const double norm_eps = eps_er.norm();

  // Translation of the error transform (the scalar part is zero).
  const Eigen::Vector3d p_e = 2.0 * (e.t * e.r.conjugate()).vec();

  const double theta = 2.0 * std::atan2(norm_eps, e.r.w());

  // Pure-translation branch: cot(theta/2) diverges, ell undefined.
  if (theta < kThetaTol) {
    return {p_e, 2.0 * eps_er};
  }

  const Eigen::Vector3d ell = eps_er / norm_eps;
  const double h = p_e.dot(ell);
  // cot(theta/2) = eta_er / norm_eps avoids 1/tan(pi/2) at theta = pi.
  const Eigen::Vector3d m =
      0.5 * (p_e.cross(ell) + (p_e - h * ell) * (e.r.w() / norm_eps));

  return {theta * m + h * ell, theta * ell};
}

// Proportional law (Proposition 2), converted to the TCP velocity.
// Returns (v_tcp, omega) for a Jacobian that expects the linear
// velocity of the TCP.
inline std::pair<Eigen::Vector3d, Eigen::Vector3d>
tcpVelocity(const DualQuat& dq, const DualQuat& dq_d, double kp = 1.0)
{
  const auto [d_e, theta_e] = poseError(dq, dq_d);
  const Eigen::Vector3d p = 2.0 * (dq.t * dq.r.conjugate()).vec();
  const Eigen::Vector3d omega = kp * theta_e;
  return {kp * d_e + omega.cross(p), omega};
}

// Restore both unit constraints of the dual quaternion.
inline DualQuat renormalise(const DualQuat& dq)
{
  const double n = dq.r.norm();
  const double rt = dq.r.coeffs().dot(dq.t.coeffs());
  DualQuat out;
  out.t.coeffs() = (dq.t.coeffs() - rt / (n * n) * dq.r.coeffs()) / n;
  out.r.coeffs() = dq.r.coeffs() / n;
  return out;
}
