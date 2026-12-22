"""bd_harness pilot: the M11 USB-C pigtail from the connector's barrel face to J1, down the free
channel on the right of the board. Prints the route, its checks and the cut length; renders it.
Run from the repo root with the CAD venv:
    C:/Users/tmiller/b123dv/Scripts/python.exe analysis/harness-2026-11-24/route_m11_pigtail.py

Assumptions (not yet measured): six loose wires of 0.8 mm OD, the largest the JST SSH-003T
crimp takes (JST SH catalog p.2), bundled round. J1 side entry: the mated SHR housing's rear is
6.25 mm from the header's back face (catalog p.1, side-entry assembly layout), the wire leaves it
along the mating axis at half the 2.95 mm mated height.
"""
import os
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
sys.path.insert(0, os.path.normpath(os.path.join(os.getcwd(), "..", "bd_harness")))
import cid_params as CP  # noqa: E402
from build123d import Pos, Rotation, import_step  # noqa: E402
from bd_harness import (Cable, Exit, RouteError, clearance, cut_length, data, report,  # noqa: E402
                        retention, route, ties)
from bd_harness.wires import Material, WireType  # noqa: E402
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
                data.concentric_diameter(7, data.awg_diameter(36)), 0.8, data.PTFE, data.COPPER,
                "OD = JST SSH-003T maximum insulation OD; gauge and insulation not measured")
cable = Cable("M11 pigtail -> J1", [wire] * 6, data.HARNESS)

barrel_face = Exit((CP.M11_CX, 119.3, CP.M11_CZ), (0, -1, 0), name="M11 barrel face")
J1 = Exit((126.70 - 96 + 6.25, 215 - 141.325, 13.2 + 1.6 + 2.95 / 2), (1, 0, 0), name="J1 SHR rear")
# Free path (probe_base_islands.py): a base rib X28..46.2 Y104.1..113.75 up to Z13.2 sits in front
# of the connector, and rail bosses reach in to X40.35 at Y84.4..96.8 and Y112.6..120. So: turn right
# behind the rib (Y114.5), climb at the board edge, run forward in the X38.0..40.35 channel.
CH_X = 39.2
VIAS = [(CH_X, 114.5, CP.M11_CZ), (CH_X, 114.5, 14.4), (CH_X, 80.0, 16.3)]

loose = Cable("M11 pigtail, one loose wire", [wire], data.HARNESS)
attempts = {
    "six wires bundled (NASA min: 3 x OD bend, 3 x OD straight)": (cable, "bundled"),
    "each wire loose (same rules on the 0.8 mm wire)": (loose, "loose"),
}
for label, (cab, tag) in attempts.items():
    print(f"\n{label}: OD {cab.od:.2f} mm, bend R {cab.min_bend():.2f}, straight run "
          f"{cab.straight_run():.2f}, EI {cab.ei:.2f} N*mm2")
    try:
        r = route(cab, barrel_face, J1, via=VIAS)
    except RouteError as e:
        print(f"  CANNOT ROUTE - {e}")
        continue
    print(f"  centreline {r.length:.1f} mm, {len(r.bends)} bends")
    for b in r.bends:
        print(f"  bend at ({b.corner.X:.1f}, {b.corner.Y:.1f}, {b.corner.Z:.1f}) R{b.radius:.2f} "
              f"{b.angle_deg:.0f} deg, holds {b.moment:.2f} N*mm")
    ok = report(clearance(r, parts, min_gap=0.2), "clearance (min gap 0.2)")
    ok &= report(ties(r), "strain relief")
    report(retention(r, 28), "retention")
    print("cut length:", {k: round(v, 1) for k, v in cut_length(r, 0.0, 3.9, slack=0.05).items()})
    render([(parts["base"], "#8c8c8c", 0.35), (parts["board"], "#1a5a1f"), (parts["battery"], "#26269a"),
            (port, "#4d4d52"), (r.solid(), "#e8a020")], os.path.join(OUT, f"m11-pigtail-{tag}-top.png"), view="top")
    render([(parts["base"], "#8c8c8c", 0.35), (parts["board"], "#1a5a1f"), (parts["battery"], "#26269a"),
            (port, "#4d4d52"), (r.solid(), "#e8a020")], os.path.join(OUT, f"m11-pigtail-{tag}-iso.png"), view="iso")
    print("overall:", "PASS" if ok else "FAIL")
