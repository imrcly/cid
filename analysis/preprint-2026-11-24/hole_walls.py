"""Minimum wall from each hole to the outline (and hole to hole) in horizontal slices of a STEP."""
import sys
sys.path.insert(0, r"C:\Users\tmiller\Documents\Projects\cid")
import preprint_check as pc
from build123d import *

step, up = sys.argv[1], sys.argv[2]
zs = [float(v) for v in sys.argv[3:]]
shape = import_step(step)
if pc.UP_ROT[up]:
    shape = Rotation(*pc.UP_ROT[up]) * shape
bb = shape.bounding_box()
for z in zs:
    for f in pc._top_faces(pc._slab(shape, z, bb), z):
        ow = f.outer_wire()
        for w in f.inner_wires():
            d = w.distance_to(ow)
            if d < 1.2:
                c = w.center()
                print("z=%+.2f  hole at (%.2f, %.2f) Ø~%.2f: wall to outline %.3f mm" % (
                    z, c.X, c.Y, w.length / 3.14159, d))
