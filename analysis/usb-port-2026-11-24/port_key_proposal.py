"""The rear USB-C port's keyed hole: the built base's hole against the real barrel (caliper,
tmiller 2026-11-24, several parts: 9.15 across the flats, 10.50 over the thread crests) and the
proposed hole (each + 0.20, 0.10 a side) with its flats TOP and BOTTOM, matching the barrel's flats
as placed (port_flats_orientation.py: the STEP's flats face +-Z, parallel to the horizontal slot).
Measures the built hole, the walls round the proposed one, and renders the rear view.
Run from the repo root with the CAD venv."""
import os
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
import cid_params as CP  # noqa: E402
from build123d import Box, Circle, Plane, Pos, Rectangle, Rotation, extrude, import_step  # noqa: E402
from render3d import render  # noqa: E402

OUT = "analysis/usb-port-2026-11-24"
REAL_AF, REAL_D = 9.15, 10.50
NEW_AF, NEW_D = REAL_AF + 0.20, REAL_D + 0.20
CX, CZ = CP.M11_CX, CP.M11_CZ

base = import_step(os.path.join(CP.OUT, "cid_base.step"))
port = Pos(CX, CP.M11_FLANGE_Y - 14.5, CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step("case/hardware/usbport.stp")


def dface(af, d, flats_z):
    """Double-D section in the XZ plane, centred on the port axis; flats normal to Z or X."""
    rect = Rectangle(d + 1, af) if flats_z else Rectangle(af, d + 1)
    return Circle(d / 2) & rect


# the hole as built
y = (CP.M11_PANEL_Y + CP.M11_FLANGE_Y) / 2
sec = base & Pos(CX, y, CZ) * Box(40, 0.02, 40)
hole = Pos(CX, y, CZ) * Box(14, 0.02, 14) - sec
hb = max(hole.solids(), key=lambda s: s.volume).bounding_box()
ax, az = hb.max.X - hb.min.X, hb.max.Z - hb.min.Z
print(f"built hole at Y {y:.2f}: across X {ax:.3f}, across Z {az:.3f} "
      f"(flats {'TOP+BOTTOM' if az < ax else 'LEFT+RIGHT'})")
print(f"real barrel: flats {REAL_AF} apart TOP+BOTTOM, round {REAL_D}; proposed hole: flats {NEW_AF:.2f} "
      f"TOP+BOTTOM, round {NEW_D:.2f}, 0.10 a side")

# walls round the proposed hole: the base's material in a slab across the keyed stretch, with the
# proposed hole cut instead of the built one; the thinnest wall is the nearest other void to it
span = (CP.M11_FLANGE_Y - 0.2) - (CP.M11_PANEL_Y + 0.2)
slab_y = CP.M11_PANEL_Y + 0.2
new_tube = Pos(CX, slab_y, CZ) * (Plane.XZ * extrude(dface(NEW_AF, NEW_D, True), -span))
region = Pos(CX, slab_y + span / 2, CZ) * Box(30, span, 30)
voids = region - base - Pos(CX, slab_y + span / 2, CZ) * (Rotation(90, 0, 0) * extrude(Circle(5.7), span / 2, both=True))
print("other voids in the slab (other than the port hole):", len(voids.solids()) if voids else 0)
if voids and voids.solids():
    print(f"thinnest wall round the proposed hole: {new_tube.distance_to(voids):.3f} mm")
outer = Pos(CX, slab_y + span / 2, CZ) * Box(60, span, 60) - Pos(CX, slab_y + span / 2, CZ) * Box(59.9, span + 1, 59.9)
print(f"proposed hole bottom Z {CZ - NEW_AF / 2:.3f}, top Z {CZ + NEW_AF / 2:.3f}, sides X {CX - NEW_D / 2:.3f}..{CX + NEW_D / 2:.3f}")


def outline(af, d, flats_z, t, y0):
    ring = dface(af, d, flats_z) - dface(af - 2 * t, d - 2 * t, flats_z)
    return Pos(CX, y0, CZ) * (Plane.XZ * extrude(ring, -0.6))


def d_bottom(d, half, t, y0):
    """Option: round hole with only the BOTTOM flat, `half` below the axis (no ceiling flat to bridge)."""
    def face(dd, hh):
        return Circle(dd / 2) - Pos(0, -hh - 10) * Rectangle(dd + 2, 20)
    ring = face(d, half) - face(d - 2 * t, half - t)
    return Pos(CX, y0, CZ) * (Plane.XZ * extrude(ring, -0.6))


local = base & Pos(CX, CP.OY1 - 4, CZ) * Box(26, 10, 22)
render([(local, "#9a9a9a"), (outline(REAL_AF, REAL_D, True, 0.12, CP.OY1 + 0.05), "#e8a020"),
        (d_bottom(NEW_D, NEW_AF / 2, 0.07, CP.OY1 + 0.35), "#3070e0")],
       os.path.join(OUT, "port-key-bottom-flat.png"), view="rear")
face_y = CP.OY1 + 0.05
render([(local, "#9a9a9a"), (outline(REAL_AF, REAL_D, True, 0.12, face_y), "#e8a020"),
        (outline(NEW_AF, NEW_D, True, 0.07, face_y + 0.3), "#20b040")],
       os.path.join(OUT, "port-key-rear.png"), view="rear")
render([(local, "#9a9a9a", 0.45), (port & Pos(CX, CP.OY1 - 4, CZ) * Box(26, 30, 22), "#4d4d52")],
       os.path.join(OUT, "port-slot-rear.png"), view="rear")
