"""Geometry around the M11 pigtail run: where the wires leave the connector body, the board and
battery extents, and the free channel between the board's right edge and the case wall.
Run from the repo root with the CAD venv."""
import os
import sys

sys.path.insert(0, "case/parametric")
import cid_params as CP  # noqa: E402
from build123d import Box, Pos, Rotation, import_step  # noqa: E402

HW = "case/hardware"
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step(os.path.join(HW, "usbport.stp"))
board = Pos(-96, 215, 13.2) * import_step(os.path.join(HW, "main-board3.step"))
battery = Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * import_step(os.path.join(HW, "GM-NM103450-PCB-filler.stp")))

pb = port.bounding_box()
print(f"port Y {pb.min.Y:.2f}..{pb.max.Y:.2f}  X {pb.min.X:.2f}..{pb.max.X:.2f}  Z {pb.min.Z:.2f}..{pb.max.Z:.2f}")
# cross-section area along Y: the stub is thin, the barrel is ~O10.5
for y in [pb.min.Y + 0.2 + k for k in range(0, 14)]:
    cut = port & (Pos(CP.M11_CX, y, CP.M11_CZ) * Box(30, 0.05, 30))
    area = cut.volume / 0.05 if cut is not None else 0.0
    bb = cut.bounding_box() if cut is not None and area > 0 else None
    print(f"  Y {y:7.2f}: section {area:7.2f} mm2" + (f"  X {bb.min.X:.2f}..{bb.max.X:.2f} Z {bb.min.Z:.2f}..{bb.max.Z:.2f}" if bb else ""))
for name, s in (("board", board), ("battery", battery)):
    b = s.bounding_box()
    print(f"{name}: X {b.min.X:.2f}..{b.max.X:.2f}  Y {b.min.Y:.2f}..{b.max.Y:.2f}  Z {b.min.Z:.2f}..{b.max.Z:.2f}")
print(f"case inner wall X {CP.WX0}..{CP.WX1}, cavity Y {CP.IY0}..{CP.IY1}, PART_Z {CP.PART_Z}, IZ1 {CP.IZ1}")
