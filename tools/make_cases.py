"""Write tests/cases.csv: random inputs and the outputs of the Python listings.

The C++ test reads this file and checks that the C++ listings give the
same numbers. Run from the repository root: python tools/make_cases.py
"""
import os
import sys

import numpy as np

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(ROOT, "python"))
from pose_error import orientation_error, pose_error, pose_to_dq  # noqa: E402

rng = np.random.default_rng(1)


def rand_quat():
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


rows = []
for i in range(200):
    p, p_d = rng.normal(size=3), rng.normal(size=3)
    q, q_d = rand_quat(), rand_quat()
    if i == 0:          # pure translation
        q_d = q.copy()
    if i == 1:          # identity
        p_d, q_d = p.copy(), -q
    if i == 2:          # half turn
        c = np.array([0.0, 0.0, 0.0, 1.0])
        w1, x1, y1, z1 = c
        w2, x2, y2, z2 = q
        q_d = np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                        w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])
    th_o = orientation_error(q, q_d)
    d_e, th = pose_error(pose_to_dq(p, q), pose_to_dq(p_d, q_d))
    rows.append(np.concatenate([p, q, p_d, q_d, th_o, d_e, th]))

header = ("px,py,pz,qw,qx,qy,qz,pdx,pdy,pdz,qdw,qdx,qdy,qdz,"
          "tox,toy,toz,dex,dey,dez,tex,tey,tez")
np.savetxt(os.path.join(ROOT, "tests", "cases.csv"), np.array(rows),
           delimiter=",", header=header, comments="", fmt="%.17g")
print(f"wrote {len(rows)} cases")
