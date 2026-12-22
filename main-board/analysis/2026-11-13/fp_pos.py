"""Print board position, rotation and side of footprints (KiCad pcbnew API).

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fp_pos.py board.kicad_pcb REF [REF ...]
"""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
for ref in sys.argv[2:]:
    fp = b.FindFootprintByReference(ref)
    p = fp.GetPosition()
    bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox() if fp.GetLayer() == pcbnew.F_Cu else fp.GetCourtyard(pcbnew.B_CrtYd).BBox()
    print(f"{ref}: ({pcbnew.ToMM(p.x):.2f}, {pcbnew.ToMM(p.y):.2f}) rot {fp.GetOrientationDegrees():.0f} "
          f"{'top' if fp.GetLayer() == pcbnew.F_Cu else 'bottom'}  courtyard x {pcbnew.ToMM(bb.GetLeft()):.2f}..{pcbnew.ToMM(bb.GetRight()):.2f}"
          f" y {pcbnew.ToMM(bb.GetTop()):.2f}..{pcbnew.ToMM(bb.GetBottom()):.2f}")
