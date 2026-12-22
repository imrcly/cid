"""Which cid_bracket slice face makes OCC 8.0's 2D offset spin: the checker's slices and opening,
one face at a time, with a 60 s watchdog that dumps the stack and EXITS the process.
The face it stops on is saved as hang-face.brep for a standalone repro.   py -3 -u probe_bracket_hang.py
"""
import faulthandler, os, sys
CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, CID)
import preprint_check as pc
from build123d import import_step, offset, export_brep

br = import_step(os.path.join(CID, "case", "parametric", "out", "cid_bracket.step"))
bb = br.bounding_box()
r = pc.MIN_WALL / 2
for i in range(15):
    z = bb.min.Z + bb.size.Z * (i + 0.5) / 15
    cut = pc._slab(br, z, bb)
    if cut is None:
        continue
    for j, f in enumerate(pc._top_faces(cut, z)):
        export_brep(f, os.path.join(os.path.dirname(os.path.abspath(__file__)), "hang-face.brep"))
        for step in ("erode", "dilate"):
            print("slice %2d z %.3f face %d area %.2f holes %d: %s" % (i, z, j, f.area, len(f.inner_wires()), step), flush=True)
            faulthandler.dump_traceback_later(60, exit=True)
            try:
                g = offset(f if step == "erode" else g, -r if step == "erode" else r)
            except Exception as e:
                print("   raised %s" % type(e).__name__, flush=True)
                faulthandler.cancel_dump_traceback_later()
                break
            faulthandler.cancel_dump_traceback_later()
print("all faces done")
