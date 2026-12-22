"""bd_harness autoroute on the M11 pigtail (one loose 0.8 mm wire, the case that routes by hand in
route_m11_pigtail.py): the pathfinder picks the vias itself. Prints the route, its checks and
the cut length next to the hand route's; renders it.
Run from the repo root with the CAD venv:
    C:/Users/tmiller/b123dv/Scripts/python.exe analysis/harness-2026-11-24/autoroute_m11_pigtail.py
"""
import os
import sys
import time

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
sys.path.insert(0, os.path.normpath(os.path.join(os.getcwd(), "..", "bd_harness")))
import cid_params as CP  # noqa: E402
from build123d import Pos, Rotation, import_step  # noqa: E402
from bd_harness import Cable, Exit, autoroute, clearance, cut_length, data, report, route, ties  # noqa: E402
from bd_harness.wires import WireType  # noqa: E402
from render3d import render  # noqa: E402

HW, OUT = "case/hardware", "analysis/harness-2026-11-24"
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step(os.path.join(HW, "usbport.stp"))
parts = {
    "base": import_step(os.path.join(CP.OUT, "cid_base.step")),
    "top": import_step(os.path.join(CP.OUT, "cid_top.step")),
    "board": Pos(-96, 215, 13.2) * import_step(os.path.join(HW, "main-board3.step")),
    "battery": Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * import_step(os.path.join(HW, "GM-NM103450-PCB-filler.stp"))),
}
wire = WireType("pigtail lead (assumed 28 AWG, 0.8 OD)", 28, 7, data.awg_diameter(36),
                data.concentric_diameter(7, data.awg_diameter(36)), 0.8, data.PTFE, data.COPPER)
loose = Cable("M11 pigtail, one loose wire", [wire], data.HARNESS)
barrel_face = Exit((CP.M11_CX, 119.3, CP.M11_CZ), (0, -1, 0), name="M11 barrel face")
J1 = Exit((126.70 - 96 + 6.25, 215 - 141.325, 13.2 + 1.6 + 2.95 / 2), (1, 0, 0), name="J1 SHR rear")

hand = route(loose, barrel_face, J1, via=[(39.2, 114.5, CP.M11_CZ), (39.2, 114.5, 14.4), (39.2, 80.0, 16.3)])
t = time.time()
r = autoroute(loose, barrel_face, J1, parts, bounds=((15, 65, 5), (CP.WX1, 121, 21)), res=0.4)
print(f"autoroute {time.time() - t:.1f} s: centreline {r.length:.1f} mm (hand {hand.length:.1f}), "
      f"{len(r.bends)} bends, vias {[tuple(round(c, 2) for c in v.point) for v in r.vias]}")
for b in r.bends:
    print(f"  bend at ({b.corner.X:.1f}, {b.corner.Y:.1f}, {b.corner.Z:.1f}) R{b.radius:.2f} {b.angle_deg:.0f} deg")
ok = report(clearance(r, parts, min_gap=0.2), "clearance (min gap 0.2)")
ok &= report(ties(r), "strain relief")
print("cut length:", {k: round(v, 1) for k, v in cut_length(r, 0.0, 3.9, slack=0.05).items()})
print("overall:", "PASS" if ok else "FAIL")
scene = [(parts["base"], "#8c8c8c", 0.35), (parts["board"], "#1a5a1f"), (parts["battery"], "#26269a"), (port, "#4d4d52"),
         (hand.solid(), "#3070e0"), (r.solid(), "#e8a020")]
render(scene, os.path.join(OUT, "m11-pigtail-auto-top.png"), view="top")
render(scene, os.path.join(OUT, "m11-pigtail-auto-iso.png"), view="iso")
render(scene, os.path.join(OUT, "m11-pigtail-auto-under-board.png"), view="top", clip=("z", 12.4, -1))
