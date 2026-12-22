"""Geometry difference between a part's committed STEP (git HEAD) and its working-tree STEP: volume, bbox and
the volume of the symmetric difference. A kernel-version re-export changes the file text, not the solid.
    py -3 step_diff.py cid_top cid_bracket ...      (b123d venv, run from anywhere in the repo)
"""
import os
import subprocess
import sys
import tempfile

from build123d import import_step

ROOT = subprocess.check_output(["git", "rev-parse", "--show-toplevel"], text=True).strip()
OUT = "case/parametric/out"

for part in sys.argv[1:]:
    rel = "%s/%s.step" % (OUT, part)
    head = subprocess.check_output(["git", "-C", ROOT, "show", "HEAD:" + rel])
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
        f.write(head)
    a, b = import_step(f.name), import_step(os.path.join(ROOT, rel))
    os.unlink(f.name)
    ba, bb = a.bounding_box(), b.bounding_box()
    dbox = max(abs(x - y) for x, y in zip((*ba.min, *ba.max), (*bb.min, *bb.max)))
    sym = (a - b).volume + (b - a).volume
    print("%-18s vol %.2f -> %.2f  bbox max shift %.4f  sym-diff %.4f mm^3  %s"
          % (part, a.volume, b.volume, dbox, sym, "SAME" if sym < 0.01 and dbox < 0.001 else "CHANGED"))
