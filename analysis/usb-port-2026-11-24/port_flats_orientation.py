"""Which way the barrel's flats and the USB-C slot face once the vendor STEP is placed the way
build_assembly.py places it: the normal of each flat (planar face parallel to the barrel axis,
on the barrel) and the long axis of the slot (the line through its two R1.3 end cylinders).
Run from the repo root with the CAD venv."""
import os
import sys

sys.path.insert(0, "case/parametric")
import cid_params as CP  # noqa: E402
from build123d import GeomType, Pos, Rotation, import_step  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface  # noqa: E402

port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step(os.path.join("case/hardware", "usbport.stp"))
for f in port.faces():
    if f.geom_type == GeomType.PLANE:
        n = f.normal_at()
        if abs(n.Y) < 1e-6 and abs(f.area - 36.13) < 0.05:
            c = f.center()
            print(f"barrel flat: normal ({n.X:+.3f}, {n.Y:+.3f}, {n.Z:+.3f}) centre X {c.X - CP.M11_CX:+.3f} Z {c.Z - CP.M11_CZ:+.3f}")
ends = []
for f in port.faces():
    if f.geom_type == GeomType.CYLINDER:
        c = BRepAdaptor_Surface(f.wrapped).Cylinder()
        if abs(c.Radius() - 1.3) < 1e-3:
            p = c.Location()
            ends.append((p.X() - CP.M11_CX, p.Z() - CP.M11_CZ))
ends = sorted(set((round(x, 3), round(z, 3)) for x, z in ends))
print("slot end centres (X, Z from the axis):", ends)
