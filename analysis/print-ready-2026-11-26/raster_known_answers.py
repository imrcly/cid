"""preprint_check's raster opening against answers already known from the OCC opening:
  base  slice 4 (z+4.05): 23 plain corners, no thin material   -> nothing
  cavity slice 10 (z+10.15): the glyph ribs, OCC opening 3.288 -> thin ~3.3 mm^2
  a lone 20 x 0.5 rib (the self-test's thin wall)              -> thin, all 10 mm^2
    py -3 raster_known_answers.py
"""
import os, sys
CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, CID)
import preprint_check as pc
from build123d import import_step, Rectangle, Face

for name, path, i in (("base z+4.05", "case/parametric/out/cid_base.step", 4),
                      ("cavity z+10.15", "keypad/mold/print/mold_cavity_b123d.step", 10)):
    s = import_step(os.path.join(CID, path))
    bb = s.bounding_box()
    z = bb.min.Z + bb.size.Z * (i + 0.5) / 15
    res = [pc._thin_raster(f) for f in pc._top_faces(pc._slab(s, z, bb), z)]
    print("%-15s z %.2f  raster: %s" % (name, z, [(k, round(v, 3)) for k, v, _ in res if k] or "nothing"))
k, v, _ = pc._thin_raster(Face(Rectangle(20, 0.5).wire()))
print("%-15s raster: %s %.3f" % ("0.5 mm rib", k, v))
