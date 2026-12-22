"""Top-down section of the CID case at board height with the main board, the M11 connector and markers at
the M11 wire tail and J1's mouth, for planning the pigtail run. Uses the repo's render3d.py. Run from the repo root.

usage: py -3 pigtail_render.py OUT.png CLIP_Z
"""
import sys

from build123d import Box, Cylinder, Pos, Rotation, Sphere, import_step

sys.path.insert(0, ".")
sys.path.insert(0, "case/parametric")
import cid_params as CP  # noqa: E402
from render3d import render  # noqa: E402

out, clip_z = sys.argv[1], float(sys.argv[2])
board = Pos(-96, 215, 13.2) * import_step("case/hardware/main-board3.step")
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step("case/hardware/usbport.stp")
base = import_step("case/parametric/out/cid_base.step")
tail = Pos(CP.M11_CX, 111.30, CP.M11_CZ) * Sphere(1.6)
mouth = Pos(34.95, 73.68, 16.25) * Sphere(1.6)
# reference line: tail -> J1 mouth, straight (not a proposed route)
dx, dy = 34.95 - CP.M11_CX, 73.68 - 111.30
length = (dx * dx + dy * dy) ** 0.5
import math  # noqa: E402
line = Pos((CP.M11_CX + 34.95) / 2, (111.30 + 73.68) / 2, 16.0) * Rotation(0, 0, math.degrees(math.atan2(dy, dx)) - 90) \
    * Cylinder(0.5, length, rotation=(90, 0, 0))
render([(base, "#b8b8b8"), (board, "#3c8a4a"), (port, "#303030"), (tail, "#d02020"), (mouth, "#1060d0"),
        (line, "#d08020")], out, view="top", clip=("z", clip_z, -1))
print("written", out)
