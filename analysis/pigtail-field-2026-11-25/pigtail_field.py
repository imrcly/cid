"""Magnetic field at the two MMC5983MA magnetometers (U1, U2) from USB input current in the M11
pigtail, on both routes of analysis/harness-2026-11-24: the autoroute (orange, under the board)
and the hand route (blue, up at the board edge and down the X 38-40 channel).

The pigtail carries VBUS out on J1 pin 1 and back on GND, J1 pin 6 (live schematic). The BQ24075
runs with EN2 = VBUS, EN1 = GND: input limit K_ILIM / R24 = 1500 / 1610 / 1720 A-ohm / 1.6 kohm
= 0.94 / 1.01 / 1.08 A (datasheet, reference/bq24075.pdf). The six wires are taken as one bundle
(OD 2.4 mm) so VBUS and GND are at most 1.6 mm apart, lying the worst way, untwisted.
Sensor points: each MMC5983MA's footprint position from main-board/main-board.kicad_pcb, through
the board placement the routing scripts use (case X = x - 96, Y = 215 - y, top face Z 14.8), at
the middle of its 1.0 mm package.
Run from the repo root: py -3 analysis/pigtail-field-2026-11-25/pigtail_field.py
"""
import math
import os
import re
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
sys.path.insert(0, os.path.normpath(os.path.join(os.getcwd(), "..", "bd_harness")))
import cid_params as CP  # noqa: E402
from build123d import Pos, Rotation, Sphere, import_step  # noqa: E402
from bd_harness import Cable, Exit, Route, autoroute, data, field, report, route  # noqa: E402
from bd_harness.wires import WireType  # noqa: E402
from render3d import render  # noqa: E402

HW, OUT = "case/hardware", "analysis/pigtail-field-2026-11-25"
AMPS = 1720 / 1600                                   # K_ILIM max / R24: the most the input draws

pcb = open("main-board/main-board.kicad_pcb", encoding="utf-8").read()
sensors = {}
for block in pcb.split("\n\t(footprint ")[1:]:
    if '"MMC5983MA"' in block:
        ref = re.search(r'\(property "Reference" "([^"]+)"', block).group(1)
        x, y = map(float, re.search(r"\(at ([-\d.]+) ([-\d.]+)", block).groups())
        assert '(layer "F.Cu")' in block.split("\n")[1], ref
        sensors[ref] = (x - 96, 215 - y, 13.2 + 1.6 + 0.5)
print("sensors:", {k: tuple(round(c, 2) for c in v) for k, v in sorted(sensors.items())})

parts = {
    "base": import_step(os.path.join(CP.OUT, "cid_base.step")),
    "top": import_step(os.path.join(CP.OUT, "cid_top.step")),
    "board": Pos(-96, 215, 13.2) * import_step(os.path.join(HW, "main-board3.step")),
    "battery": Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * import_step(os.path.join(HW, "GM-NM103450-PCB-filler.stp"))),
}
wire = WireType("pigtail lead (assumed 28 AWG, 0.8 OD)", 28, 7, data.awg_diameter(36),
                data.concentric_diameter(7, data.awg_diameter(36)), 0.8, data.PTFE, data.COPPER)
barrel_face = Exit((CP.M11_CX, 119.3, CP.M11_CZ), (0, -1, 0), name="M11 barrel face")
J1 = Exit((126.70 - 96 + 6.25, 215 - 141.325, 13.2 + 1.6 + 2.95 / 2), (1, 0, 0), name="J1 SHR rear")
loose = Cable("M11 pigtail, one loose wire", [wire], data.HARNESS)
bundle = Cable("M11 pigtail, six wires together", [wire] * 6, data.HARNESS)
print(f"bundle OD {bundle.od:.2f}, VBUS-GND up to {bundle.od - wire.od:.2f} mm apart, {AMPS:.3f} A")
routes = {
    "autoroute": autoroute(loose, barrel_face, J1, parts, bounds=((15, 65, 5), (CP.WX1, 121, 21)), res=0.4),
    "hand route": route(loose, barrel_face, J1, via=[(39.2, 114.5, CP.M11_CZ), (39.2, 114.5, 14.4), (39.2, 80.0, 16.3)]),
}
for name, r in routes.items():
    pigtail = Route(bundle, r.start, r.end, r.centreline)
    rows = field(sensors, pairs=[(pigtail, AMPS)])
    report(rows, f"{name} ({r.length:.1f} mm): field at the magnetometers")
    for ref, p in sorted(sensors.items()):
        near = min(((r.centreline @ (k / 2000)) - p).length for k in range(2001))
        b = next(row["uT"] for row in rows if row["point"] == ref and row["cable"] == "total")
        print(f"  {ref}: pigtail {near:.1f} mm away; {b:.2f} uT = {b / AMPS * 1000:.0f} nT per A; heading error "
              f"{math.degrees(math.atan(b / 20)):.1f} deg in a 20 uT horizontal field, if across it")

marks = [(Pos(*p) * Sphere(1.5), "#e02020") for p in sensors.values()]
scene = [(parts["board"], "#1a5a1f", 0.5), (parts["battery"], "#26269a", 0.5),
         (routes["autoroute"].solid(), "#e8a020"), (routes["hand route"].solid(), "#3070e0")] + marks
render(scene, os.path.join(OUT, "pigtail-and-magnetometers-top.png"), view="top")
render(scene, os.path.join(OUT, "pigtail-and-magnetometers-iso.png"), view="iso")
