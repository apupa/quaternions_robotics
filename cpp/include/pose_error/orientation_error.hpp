#pragma once

#include <Eigen/Dense>
#include <cmath>

// Eigen stores quaternions xyzw internally but constructs them
// scalar-first: Quaterniond(w, x, y, z).
inline Eigen::Vector3d orientationError(const Eigen::Quaterniond& q,
                                        const Eigen::Quaterniond& q_d)
{
  constexpr double kEpsTol = 1e-8;

  Eigen::Quaterniond q_e = q_d * q.conjugate();

  // Shortest arc: enforce eta_e >= 0.
  if (q_e.w() < 0.0) {
    q_e.coeffs() = -q_e.coeffs();
  }

  const Eigen::Vector3d eps_e = q_e.vec();
  const double norm_eps = eps_e.norm();

  // Near-identity branch.
  if (norm_eps < kEpsTol) {
    return 2.0 * eps_e;
  }

  return 2.0 * eps_e / norm_eps * std::atan2(norm_eps, q_e.w());
}

inline Eigen::Vector3d control(const Eigen::Quaterniond& q,
                               const Eigen::Quaterniond& q_d,
                               double kp = 1.0)
{
  return kp * orientationError(q, q_d);
}
