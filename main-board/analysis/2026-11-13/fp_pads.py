"""Print pad geometry of footprints as placed in a .kicad_pcb, in footprint-local mm (KiCad pcbnew API).

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fp_pads.py board.kicad_pcb REF [REF ...]
"""
import sys

import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
for ref in sys.argv[2:]:
    fp = board.FindFootprintByReference(ref)
    print(f"{ref} {fp.GetFPIDAsString()} rot {fp.GetOrientationDegrees():.1f}")
    for p in sorted(fp.Pads(), key=lambda p: p.GetNumber()):
        # footprint-local: undo the footprint's placement
        local = p.GetFPRelativePosition()
        sz = p.GetSize(pcbnew.F_Cu)
        print(f"   pad {p.GetNumber():>3}  x {pcbnew.ToMM(local.x):7.3f}  y {pcbnew.ToMM(local.y):7.3f}"
              f"  w {pcbnew.ToMM(sz.x):5.3f}  h {pcbnew.ToMM(sz.y):5.3f}  net {p.GetNetname()}")
