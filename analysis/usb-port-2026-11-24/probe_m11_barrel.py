"""The M11 USB-C receptacle's barrel in its vendor STEP (case/hardware/usbport.stp), in the STEP's
own frame: every planar face parallel to the barrel axis (the anti-rotation flats) with its
distance from the axis, and every cylindrical face's radius and axial extent. Compared with the
caliper readings: flats 9.15 across, thread 10.50 over the crests.
Run from the repo root with the CAD venv."""
from collections import defaultdict

from build123d import GeomType, Vector, import_step
from OCP.BRepAdaptor import BRepAdaptor_Surface

part = import_step("case/hardware/usbport.stp")
bb = part.bounding_box()
print(f"bbox X {bb.min.X:.3f}..{bb.max.X:.3f}  Y {bb.min.Y:.3f}..{bb.max.Y:.3f}  Z {bb.min.Z:.3f}..{bb.max.Z:.3f}")

cyl = defaultdict(list)
for f in part.faces():
    if f.geom_type == GeomType.CYLINDER:
        c = BRepAdaptor_Surface(f.wrapped).Cylinder()
        d, p = c.Axis().Direction(), c.Location()
        key = (round(c.Radius(), 3), (round(abs(d.X()), 2), round(abs(d.Y()), 2), round(abs(d.Z()), 2)))
        fb = f.bounding_box()
        cyl[key].append((round(fb.min.Z, 2), round(fb.max.Z, 2), round(p.X(), 2), round(p.Y(), 2)))
print("cylindrical faces: radius (D), axis dir -> [z extents, axis x, y]")
for (r, d), v in sorted(cyl.items()):
    print(f"  R {r:.3f} (D {2 * r:.3f}) dir {d}: {sorted(set(v))[:6]}")

print("planar faces parallel to Z (axis assumed Z), distance from the Z axis through the barrel centre:")
for f in part.faces():
    if f.geom_type == GeomType.PLANE:
        n = f.normal_at()
        if abs(n.Z) < 1e-6:
            c = f.center()
            fb = f.bounding_box()
            print(f"  normal ({n.X:+.3f}, {n.Y:+.3f}) d {abs(Vector(c.X, c.Y, 0).dot(Vector(n.X, n.Y, 0))):.3f}  "
                  f"z {fb.min.Z:.2f}..{fb.max.Z:.2f}  area {f.area:.2f}")
