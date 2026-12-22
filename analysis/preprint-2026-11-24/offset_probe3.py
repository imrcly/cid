"""Grow back an eroded slice keeping every wire OCC returns (outer + pinched-off loops)."""
import sys, time
sys.path.insert(0, r"C:\Users\tmiller\Documents\Projects\cid")
import preprint_check as pc
from build123d import *
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.GeomAbs import GeomAbs_JoinType
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_WIRE
from OCP.TopoDS import TopoDS


def _wires_of(w, d):
    mk = BRepOffsetAPI_MakeOffset()
    mk.Init(GeomAbs_JoinType.GeomAbs_Arc)
    mk.AddWire(w.wrapped)
    mk.Perform(d)
    out, ex = [], TopExp_Explorer(mk.Shape(), TopAbs_WIRE)
    while ex.More():
        out.append(Wire(TopoDS.Wire_s(ex.Current())))
        ex.Next()
    return out


step, z, up = sys.argv[1], float(sys.argv[2]), (sys.argv[3] if len(sys.argv) > 3 else "+z")
shape = import_step(step)
if pc.UP_ROT[up]:
    shape = Rotation(*pc.UP_ROT[up]) * shape
f = pc._top_faces(pc._slab(shape, z, shape.bounding_box()), z)[0]
r = pc.MIN_WALL / 2
t = time.time()
er = offset(f, -r)
faces = []
for ef in er.faces():
    outs = sorted(_wires_of(ef.outer_wire(), r), key=lambda w: Face(w).area, reverse=True)
    print("  outline grew into %d wire(s): areas %s" % (len(outs), ["%.2f" % Face(w).area for w in outs]))
    for w in outs[1:]:
        c = w.center()
        print("    pinched loop at (%.2f, %.2f)" % (c.X, c.Y))
    holes = outs[1:] + [h for w in ef.inner_wires() for h in _wires_of(w, -r)]
    faces.append(Face(outs[0], holes))
opened = sum(x.area for x in faces)
lost = f.area - opened
print("opened %.3f of %.3f -> lost %.3f mm2  (%.1f s)" % (opened, f.area, lost, time.time() - t))
try:
    gone = f - Compound(faces)
    for g in sorted(gone.faces(), key=lambda x: -x.area)[:5]:
        c = g.center()
        print("    lost piece %.3f mm2 at (%.2f, %.2f)" % (g.area, c.X, c.Y))
except Exception as ex:
    print("location boolean failed:", ex)
