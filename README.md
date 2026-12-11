# Pose error with quaternions and dual quaternions: reference implementations

Python and C++ code of the appendix of

> A. Pupa, D. Onfiani, C. Secchi,
> *Pose Error in Robotics: A Geometric Tutorial with Complex Numbers, Quaternions and Dual Quaternions*.

The PDF of the paper is in [paper/pose_error_in_robotics.pdf](paper/pose_error_in_robotics.pdf).

The files contain the appendix listings without changes, so the code can be copied without retyping it from the PDF.

| Paper | Python | C++ |
|---|---|---|
| Quaternion orientation error (Algorithm 2) | `orientation_error`, `control` in [python/pose_error.py](python/pose_error.py) | `orientationError`, `control` in [cpp/include/pose_error/orientation_error.hpp](cpp/include/pose_error/orientation_error.hpp) |
| Dual quaternion pose error (Algorithm 3) | `pose_error`, `tcp_velocity`, `pose_to_dq`, `renormalise` in [python/pose_error.py](python/pose_error.py) | `poseError`, `tcpVelocity`, `poseToDq`, `renormalise` in [cpp/include/pose_error/pose_error.hpp](cpp/include/pose_error/pose_error.hpp) |

## Conventions

- Quaternions are scalar-first, $q = [\eta, \epsilon^\top]^\top$. In C++ they are Eigen quaternions built as `Quaterniond(w, x, y, z)`.
- The error is $q_e = q_d \otimes q^*$, so the angular velocity and the twist are expressed in the world frame (spatial twist).
- A pose is the pair $(q_r, q_t)$, with $q_t = \frac{1}{2}\,(0, p) \otimes q_r$.
- `pose_error` returns $(d_e, \theta_e)$, linear part first. $d_e$ is the linear velocity of the point at the world origin. `tcp_velocity` converts it to the linear velocity of the TCP, $d_e + \theta_e \times p$.

## Use

Python needs only NumPy:

```python
import numpy as np
from pose_error import orientation_error, pose_error, pose_to_dq

theta_e = orientation_error(q, q_d)
d_e, theta_e = pose_error(pose_to_dq(p, q), pose_to_dq(p_d, q_d))
```

C++ is header-only and needs Eigen 3.3 or newer and C++17:

```cmake
add_subdirectory(pose_error)
target_link_libraries(my_target PRIVATE pose_error)
```

```cpp
#include "pose_error/orientation_error.hpp"
#include "pose_error/pose_error.hpp"

Eigen::Vector3d theta_e = orientationError(q, q_d);
auto [d_e, theta_e2] = poseError(poseToDq(p, q), poseToDq(p_d, q_d));
```

## Tests

```bash
pytest tests/test_python.py          # or: python tests/test_python.py
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

- The Python tests check each error against its definition. The rotation vector $\theta_e$, or the twist $(d_e, \theta_e)$, held for unit time must take the current orientation or pose to the desired one. They cover random cases, the identity, the double cover ($q$ and $-q$), rotations by $\pi$ and pure translations.
- The C++ test checks that the C++ code gives the same numbers as the Python code on the 200 cases in `tests/cases.csv`. The file is written by `tools/make_cases.py`.
- `tools/check_appendix.py path/to/A_reference_implementations.tex` checks that the code is still identical to the appendix.

## Citation

If you use this code, please cite the paper (reference to be completed upon publication).

## License

MIT, see [LICENSE](LICENSE).
