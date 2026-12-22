"""Which grow-back variant survives the eroded bracket slice outline?"""
import sys
sys.path.insert(0, r"C:\Users\tmiller\Documents\Projects\cid")
import preprint_check as pc
from build123d import *

shape = import_step(sys.argv[1])
z = float(sys.argv[2])
f = pc._top_faces(pc._slab(shape, z, shape.bounding_box()), z)[0]
r = pc.MIN_WALL / 2
ef = offset(f, -r).faces()[0]
ow = ef.outer_wire()
print("eroded outline: %d edges, shortest %s" % (len(ow.edges()), ["%.5f" % e.length for e in sorted(ow.edges(), key=lambda e: e.length)[:6]]))
print("eroded face valid:", ef.is_valid, " outline closed:", ow.is_closed)
es = ow.edges()
near = []
for i in range(len(es)):
    for j in range(i + 2, len(es)):
        if i == 0 and j == len(es) - 1:
            continue
        d = es[i].distance_to(es[j])
        if d < 0.05:
            near.append((d, i, j, es[i].center(), es[j].center()))
for d, i, j, a, b in sorted(near)[:6]:
    print("non-adjacent edges %d,%d only %.4f apart  at (%.2f,%.2f) / (%.2f,%.2f)" % (i, j, d, a.X, a.Y, b.X, b.Y))
for w in ef.inner_wires():
    dd = w.distance_to(ow)
    if dd < 0.05:
        c = w.center()
        print("hole near outline: %.4f apart, hole centre (%.2f,%.2f)" % (dd, c.X, c.Y))
kinds = {}
for e in ow.edges():
    kinds[str(e.geom_type)] = kinds.get(str(e.geom_type), 0) + 1
print("eroded outline edge types:", kinds)
def _poly(w, chord=0.01):
    n = max(64, int(w.length / chord))
    return Polyline(*[w.position_at(i / n) for i in range(n)], close=True)
try:
    g = offset(Face(_poly(ow)), r)
    print("polyline-rebuilt outline +r ok, area %.2f" % sum(x.area for x in g.faces()))
except Exception as ex:
    print("polyline-rebuilt outline FAIL", str(ex)[:80])
print("Face(ow) area %.2f, normal Z %.3f; eroded face normal Z %.3f; original face normal Z %.3f" % (
    Face(ow).area, Face(ow).normal_at().Z, ef.normal_at().Z, f.normal_at().Z))
tries = {
    "face ARC NEGATIVE r": lambda: offset(Face(ow), -r),
    "original outline +r": lambda: offset(Face(f.outer_wire()), r),
    "original face +r": lambda: offset(f, r),
    "face ARC": lambda: offset(Face(ow), r),
    "face INTERSECTION": lambda: offset(Face(ow), r, kind=Kind.INTERSECTION),
    "wire offset_2d ARC": lambda: Face(ow.offset_2d(r)),
    "fixed wire ARC": lambda: offset(Face(ow.fix()), r),
    "clean face ARC": lambda: offset(ef.clean(), r),
    "eroded at 0.449 then ARC": lambda: offset(offset(f, -0.449).faces()[0], 0.449),
}
for name, fn in tries.items():
    try:
        res = fn()
        print("%-26s ok   area %.2f" % (name, sum(x.area for x in res.faces())))
    except Exception as ex:
        print("%-26s FAIL %s" % (name, str(ex)[:70]))
