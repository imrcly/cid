"""Geometry drift of every regenerated printed STEP against the committed (HEAD) copy.

The STEP text differs whenever the OCC kernel changes, so this compares the solids: volume, bbox and
the boolean symmetric difference (new - old) + (old - new). Run from anywhere:  py -3 compare_head.py
"""
import os, subprocess, sys, tempfile
from build123d import import_step

CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
PARTS = [
    "case/parametric/out/cid_base.step", "case/parametric/out/cid_top.step",
    "case/parametric/out/cid_laser_clip.step", "case/parametric/out/cid_bracket.step",
    "case/parametric/out/cid_m11_nut.step", "case/parametric/out/cid_gasket_mould.step",
    "keypad/models/cid_keypad_b123d.step",
    "keypad/mold/mold_cavity_b123d.step", "keypad/mold/mold_core_b123d.step",
    "keypad/mold/print/mold_cavity_b123d.step", "keypad/mold/print/mold_core_b123d.step",
]
TOL = 0.01   # mm^3 of symmetric difference counted as identical


def head(rel):
    blob = subprocess.run(["git", "-C", CID, "show", "HEAD:" + rel], capture_output=True, check=True).stdout
    fd, p = tempfile.mkstemp(suffix=".step")
    os.write(fd, blob); os.close(fd)
    try:
        return import_step(p)
    finally:
        os.remove(p)


def bb(s):
    b = s.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)


bad = 0
print("%-44s %11s %11s %9s %9s %10s" % ("part", "vol HEAD", "vol new", "dVol", "dBbox", "symdiff"))
for rel in PARTS:
    old, new = head(rel), import_step(os.path.join(CID, rel))
    dbb = max(abs(a - b) for a, b in zip(bb(old), bb(new)))
    sd = (new - old).volume + (old - new).volume
    same = sd <= TOL and dbb <= 1e-3
    bad += not same
    print("%-44s %11.3f %11.3f %9.4f %9.5f %10.4f  %s" %
          (rel, old.volume, new.volume, new.volume - old.volume, dbb, sd, "same" if same else "CHANGED"))
print("RESULT:", "no geometry drift" if bad == 0 else "%d part(s) changed" % bad)
sys.exit(1 if bad else 0)
