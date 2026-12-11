"""Check that the code in this repository is identical to the appendix listings.

Usage: python tools/check_appendix.py path/to/A_reference_implementations.tex
"""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..")

tex = open(sys.argv[1]).read()
listings = re.findall(r"\\begin\{lstlisting\}\[language=[^\]]*\]\n(.*?)\\end\{lstlisting\}",
                      tex, re.S)
if len(listings) != 4:
    sys.exit(f"expected 4 listings, found {len(listings)}")

py = open(os.path.join(ROOT, "python", "pose_error.py")).read()
hpp = os.path.join(ROOT, "cpp", "include", "pose_error")
checks = {
    "Python, quaternion": listings[0] in py,
    "C++, quaternion": open(os.path.join(hpp, "orientation_error.hpp")).read()
    == "#pragma once\n\n" + listings[1],
    "Python, dual quaternion": listings[2] in py,
    "C++, dual quaternion": open(os.path.join(hpp, "pose_error.hpp")).read()
    == "#pragma once\n\n" + listings[3],
}
for name, ok in checks.items():
    print(("ok      " if ok else "DIFFERS ") + name)
sys.exit(0 if all(checks.values()) else 1)
