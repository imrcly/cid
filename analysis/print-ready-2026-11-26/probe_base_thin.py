"""What preprint_check's thin flag on cid_base at z+4.05 removes: every piece the opening loses,
with its size, using the checker's own slice and opening.   py -3 probe_base_thin.py
"""
import os, sys
CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, CID)
import preprint_check as pc
from build123d import import_step, offset

base = import_step(os.path.join(CID, "case", "parametric", "out", "cid_base.step"))
bb = base.bounding_box()
z = bb.min.Z + bb.size.Z * (4 + 0.5) / 15          # slice 4 of 15, the one flagged (+4.05)
faces = pc._top_faces(pc._slab(base, z, bb), z)
print("slice z %.2f: %d face(s)" % (z, len(faces)))
r = pc.MIN_WALL / 2
for f in faces:
    try:
        opened = offset(offset(f, -r), r)
    except Exception:
        opened = pc._dilate(offset(f, -r), r)
    lost = f.area - sum(x.area for x in opened.faces())
    if lost <= pc.MIN_AREA:
        continue
    print("face area %.1f lost %.3f mm^2:" % (f.area, lost))
    for p in sorted((f - opened).faces(), key=lambda x: -x.area):
        if p.area < 0.01:
            continue
        b = p.bounding_box()
        print("   %.3f mm^2  X %.2f..%.2f  Y %.2f..%.2f  (%.2f x %.2f)" %
              (p.area, b.min.X, b.max.X, b.min.Y, b.max.Y, b.size.X, b.size.Y))
