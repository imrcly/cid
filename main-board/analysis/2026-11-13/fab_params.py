"""Fab-order numbers from a .kicad_pcb (KiCad pcbnew API): board size, layer count, min track,
via sizes/drills and their annular rings, PTH/NPTH hole sizes.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fab_params.py board.kicad_pcb
"""
import sys
from collections import Counter

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
mm = pcbnew.ToMM
bb = b.GetBoardEdgesBoundingBox()
print(f"board {mm(bb.GetWidth()):.2f} x {mm(bb.GetHeight()):.2f} mm, copper layers {b.GetCopperLayerCount()}, "
      f"thickness {mm(b.GetDesignSettings().GetBoardThickness()):.2f} mm")
widths = Counter(round(mm(t.GetWidth()), 3) for t in b.GetTracks() if t.GetClass() == "PCB_TRACK")
print("track widths (mm: count):", dict(sorted(widths.items())))
vias = Counter((round(mm(v.GetWidth(pcbnew.F_Cu)), 3), round(mm(v.GetDrillValue()), 3))
               for v in b.GetTracks() if v.GetClass() == "PCB_VIA")
for (d, h), n in sorted(vias.items()):
    print(f"via {d} / {h} mm x{n}: annular {(d - h) / 2:.3f} mm")
holes = Counter()
for fp in b.GetFootprints():
    for p in fp.Pads():
        if p.GetDrillSize().x > 0:
            kind = "NPTH" if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH else "PTH"
            holes[(kind, fp.GetReference()[:1] + "*", round(mm(p.GetDrillSize().x), 3), round(mm(p.GetSizeX()), 3))] += 1
for (kind, ref, h, pad), n in sorted(holes.items()):
    print(f"{kind} {ref} hole {h} pad {pad} x{n}")
