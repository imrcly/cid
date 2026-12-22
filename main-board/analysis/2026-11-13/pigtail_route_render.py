"""Draw a proposed M11-pigtail route (tail -> over the battery -> J1's channel -> up -> J1 plug rear) as a tube in
the CID case assembly, print its length, and render it. Battery box from cid_params' stack-up comment.
Run from the repo root.

usage: py -3 pigtail_route_render.py OUT_PREFIX
"""
import math
import sys

from build123d import Align, Box, Cylinder, Plane, Pos, Rotation, Sphere, Vector, import_step

sys.path.insert(0, ".")
sys.path.insert(0, "case/parametric")
import cid_params as CP  # noqa: E402
from render3d import render  # noqa: E402

prefix = sys.argv[1]
routes = {
    # M11 wire tail -> rise over the battery's rear edge -> diagonal over the battery top -> out to J1's edge
    # channel -> up to J1 height -> back into the SHR-06V-S rear (plug ~4.4 long, J1 mouth X 34.95)
    "J1 (M11 pigtail)": [(21.0, 118.1, 9.2), (21.0, 113.3, 11.6), (37.0, 74.6, 11.6), (41.0, 73.7, 11.6),
                         (41.0, 73.7, 16.25), (39.35, 73.7, 16.25)],
    # case rev V: the 2.0" module's front PH2.0 header; mated PHR-8 rear (verify_fits: X 12.1..29.9, Y ..17.95,
    # Z 18.7..24.3) -> down through the bracket opening into the layer under the bracket (Z 18.8..20.9) -> back
    # over the laser to Y 60.5 -> diagonal over the board -> J5's edge channel -> down to J5 height -> SHR-08V-S rear
    "J5 (display cable)": [(21.0, 17.95, 21.5), (21.0, 21.0, 19.85), (21.0, 60.5, 19.85), (41.0, 98.79, 19.85),
                           (41.0, 98.79, 16.25), (39.35, 98.79, 16.25)],
}
tube = None
for name, pts in routes.items():
    legs = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    print(f"{name}: legs mm", ", ".join(f"{l:.1f}" for l in legs), f"| route {sum(legs):.1f} mm")
    for a, b in zip(pts, pts[1:]):
        d = Vector(*b) - Vector(*a)
        seg = Plane(origin=a, z_dir=d) * Cylinder(0.6, d.length, align=(Align.CENTER, Align.CENTER, Align.MIN))
        tube = seg if tube is None else tube + seg
    for p in pts:
        tube = tube + Pos(*p) * Sphere(0.6)

board = Pos(-96, 215, 13.2) * import_step("case/hardware/main-board3.step")
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step("case/hardware/usbport.stp")
base = import_step("case/parametric/out/cid_base.step")
battery = Pos((3.9 + 37.9) / 2, (57.5 + 107.5) / 2, 5.0) * Box(34.0, 50.0, 10.0)
lcd = CP.lcd_module()
parts = [(base, "#b8b8b8"), (battery, "#c9a227", 0.55), (board, "#3c8a4a", 0.35), (port, "#303030"),
         (lcd, "#1f4fa8", 0.5), (tube, "#e0261b")]
render(parts, f"{prefix}-iso.png", view="iso", clip=("z", 19.5, -1))
render(parts, f"{prefix}-right.png", view="right", clip=("x", 30.0))
print("written", prefix)
