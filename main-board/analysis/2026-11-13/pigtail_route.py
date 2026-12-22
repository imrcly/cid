"""Measure the M11 pigtail run in the CID case assembly: where the M11 connector's wire tail ends, where J1's
mouth is, how much room the case leaves beyond J1's mouth and along the board's right edge, and a routed
length estimate. Placements copy case/parametric/build_assembly.py.

usage: py -3 pigtail_route.py   (run from the repo root)
"""
import sys

from build123d import Box, Pos, Rotation, import_step

sys.path.insert(0, "case/parametric")
import cid_params as CP  # noqa: E402

board = Pos(-96, 215, 13.2) * import_step("case/hardware/main-board3.step")
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step("case/hardware/usbport.stp")
base = import_step("case/parametric/out/cid_base.step")
top = import_step("case/parametric/out/cid_top.step")

pb = port.bounding_box()
tail = (CP.M11_CX, pb.min.Y, CP.M11_CZ)
print(f"M11 connector Y {pb.min.Y:.2f}..{pb.max.Y:.2f}; wire tail end at X {tail[0]:.2f} Y {tail[1]:.2f} Z {tail[2]:.2f}")
bb = board.bounding_box()
print(f"board X {bb.min.X:.2f}..{bb.max.X:.2f}  Y {bb.min.Y:.2f}..{bb.max.Y:.2f}  Z {bb.min.Z:.2f}..{bb.max.Z:.2f}")

# J1 (board 128.375, 141.325, rot 90): body x 126.70..130.95, mouth at board x 130.95; header 2.9 mm tall on the top face
j1_y = 215 - 141.325
mouth_x = 130.95 - 96
board_top = 13.2 + 1.6
j1_z = board_top + 1.45
print(f"J1 mouth at X {mouth_x:.2f} Y {j1_y:.2f} Z {j1_z:.2f} (board top Z {board_top:.2f})")


def first_hit(shapes, x0, x1, y, z, w=0.4):
    """Smallest X where a thin bar from x0 to x1 at (y, z) meets any of the shapes."""
    bar = Pos((x0 + x1) / 2, y, z) * Box(x1 - x0, w, w)
    xs = []
    for s in shapes:
        cut = s & bar
        if cut is not None and cut.volume > 1e-6:
            xs.append(cut.bounding_box().min.X)
    return min(xs) if xs else None


hit = first_hit([base, top], mouth_x, mouth_x + 15, j1_y, j1_z)
print(f"case wall beyond J1's mouth at X {hit:.2f}: {hit - mouth_x:.2f} mm free in front of the mouth" if hit else "no wall within 15 mm")
for y in (j1_y, 85.0, 95.0, 105.0, 114.0):
    h = first_hit([base, top], bb.max.X - 0.01, bb.max.X + 10, y, board_top + 0.5)
    print(f"  edge gap at Y {y:6.2f}: board edge X {bb.max.X:.2f} -> wall X {h:.2f} = {h - bb.max.X:.2f} mm" if h else f"  Y {y}: open")

# routed estimate: tail -> out to the edge gap -> forward along the edge -> up -> into J1's mouth
gap_x = bb.max.X + 0.5
legs = [abs(gap_x - tail[0]), abs(tail[1] - j1_y), abs(j1_z - tail[2]), abs(gap_x - mouth_x)]
print(f"straight line tail->mouth {((tail[0]-mouth_x)**2 + (tail[1]-j1_y)**2 + (tail[2]-j1_z)**2) ** 0.5:.1f} mm")
print(f"routed along the board edge {sum(legs):.1f} mm (legs X {legs[0]:.1f}, Y {legs[1]:.1f}, Z {legs[2]:.1f}, into mouth {legs[3]:.1f})")
