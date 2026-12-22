"""Every drilled hole on the board (vias, PTH and NPTH pads, slots by their smaller side), counted by size,
and each one under LIMIT mm listed with its location.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" holes_under.py BOARD.kicad_pcb [LIMIT_MM]
"""
import sys
from collections import Counter

import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
limit = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
holes = []  # (drill mm, kind, where)
for t in board.GetTracks():
    if t.GetClass() == "PCB_VIA":
        p = t.GetPosition()
        holes.append((pcbnew.ToMM(t.GetDrillValue()), "via", f"{t.GetNetname()} @ ({pcbnew.ToMM(p.x):.2f}, {pcbnew.ToMM(p.y):.2f})"))
for fp in board.GetFootprints():
    for pad in fp.Pads():
        d = pad.GetDrillSize()
        if d.x == 0 and d.y == 0:
            continue
        kind = "NPTH" if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH else "PTH"
        if d.x != d.y:
            kind += " slot"
        dnp = " (DNP)" if fp.IsDNP() else ""
        holes.append((pcbnew.ToMM(min(d.x, d.y)), kind, f"{fp.GetReference()}.{pad.GetNumber()}{dnp}"))

counts = Counter((round(d, 4), k.split()[0] if k != "via" else k) for d, k, _ in holes)
print(f"{len(holes)} holes on the board, by size:")
for (d, k), n in sorted(counts.items()):
    print(f"  {d:.3f} mm  {k:5}  x {n}")
under = sorted(h for h in holes if h[0] < limit - 1e-9)
print(f"under {limit} mm: {len(under)}")
for d, k, where in under:
    print(f"  {d:.3f} mm  {k}  {where}")
