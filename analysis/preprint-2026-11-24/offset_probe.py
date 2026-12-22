"""Why does preprint_check's 2D offset fail on a slice face? Erode, then try growing it back.

usage: offset_probe.py <step> <z> [<up axis, e.g. -z>]"""
import sys, traceback
sys.path.insert(0, r"C:\Users\tmiller\Documents\Projects\cid")
import preprint_check as pc
from build123d import *

step, z = sys.argv[1], float(sys.argv[2])
rot = sys.argv[3] if len(sys.argv) > 3 else "+z"
shape = import_step(step)
if pc.UP_ROT[rot]:
    shape = Rotation(*pc.UP_ROT[rot]) * shape
bb = shape.bounding_box()
cut = pc._slab(shape, z, bb)
for f in pc._top_faces(cut, z):
    kinds = {}
    for e in f.edges():
        kinds[e.geom_type] = kinds.get(e.geom_type, 0) + 1
    print("face area %.2f, %d inner wires, edges %s" % (f.area, len(f.inner_wires()), kinds))
    short = sorted(f.edges(), key=lambda e: e.length)[:5]
    print("  shortest edges:", ["%.4f" % e.length for e in short])
    try:
        er = offset(f, -pc.MIN_WALL / 2)
        print("  erode ->", type(er).__name__, len(er.faces()), "faces, area %.2f" % sum(x.area for x in er.faces()))
        for i, ef in enumerate(er.faces()):
            try:
                print("   dilate face %d (%.2f mm2, %d inner) -> %.2f" % (
                    i, ef.area, len(ef.inner_wires()), sum(x.area for x in offset(ef, pc.MIN_WALL / 2).faces())))
            except Exception as ex:
                print("   dilate face %d (%.2f mm2) FAILED: %s %s" % (i, ef.area, type(ex).__name__, str(ex)[:100]))
        try:
            print("  dilate whole ->", sum(x.area for x in offset(er, pc.MIN_WALL / 2).faces()))
        except Exception as ex:
            print("  dilate whole FAILED:", type(ex).__name__, str(ex)[:120])
        r = pc.MIN_WALL / 2
        for ef in er.faces():
            d = offset(Face(ef.outer_wire()), r)
            print("   outline %.2f -> grown %.2f" % (Face(ef.outer_wire()).area, sum(x.area for x in d.faces())))
            for w in ef.inner_wires():
                h = Face(w)
                try:
                    s = offset(h, -r)
                    print("   hole %.3f -> shrunk %.3f" % (h.area, sum(x.area for x in s.faces())))
                    d = d - s
                except Exception as ex:
                    print("   hole %.3f shrink FAILED: %s" % (h.area, str(ex)[:80]))
            print("  per-wire dilate -> %.2f  (lost %.3f)" % (sum(x.area for x in d.faces()), f.area - sum(x.area for x in d.faces())))
    except Exception as ex:
        print("  erode FAILED:", type(ex).__name__, str(ex)[:120])
    print("  _thin ->", pc._thin(f)[:2])
