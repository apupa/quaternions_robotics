// Checks that the C++ listings give the same numbers as the Python ones,
// on the cases written by code/python/tests/make_cases.py.
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "pose_error/orientation_error.hpp"
#include "pose_error/pose_error.hpp"

int main(int argc, char** argv)
{
  const std::string path = argc > 1 ? argv[1] : "cases.csv";
  std::ifstream in(path);
  if (!in) {
    std::fprintf(stderr, "cannot open %s\n", path.c_str());
    return 2;
  }
  std::string line;
  std::getline(in, line);  // header

  int n = 0, fail = 0;
  double worst = 0.0;
  while (std::getline(in, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    if (v.size() != 23) continue;

    const Eigen::Vector3d p(v[0], v[1], v[2]);
    const Eigen::Quaterniond q(v[3], v[4], v[5], v[6]);
    const Eigen::Vector3d p_d(v[7], v[8], v[9]);
    const Eigen::Quaterniond q_d(v[10], v[11], v[12], v[13]);
    const Eigen::Vector3d th_o(v[14], v[15], v[16]);
    const Eigen::Vector3d d_e(v[17], v[18], v[19]);
    const Eigen::Vector3d th(v[20], v[21], v[22]);

    const Eigen::Vector3d th_o_cpp = orientationError(q, q_d);
    const auto [d_e_cpp, th_cpp] = poseError(poseToDq(p, q), poseToDq(p_d, q_d));

    const double err = std::max({(th_o_cpp - th_o).norm(),
                                 (d_e_cpp - d_e).norm(),
                                 (th_cpp - th).norm()});
    worst = std::max(worst, err);
    if (err > 1e-12) {
      std::fprintf(stderr, "case %d: difference %.3g\n", n, err);
      ++fail;
    }
    ++n;
  }
  std::printf("%d cases, %d failures, largest difference %.3g\n", n, fail, worst);
  return (n > 0 && fail == 0) ? 0 : 1;
}
