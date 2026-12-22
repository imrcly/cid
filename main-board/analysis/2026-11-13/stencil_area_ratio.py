"""Smallest paste apertures on the board and their stencil area ratio (L*W / (2*(L+W)*T)) at 0.10/0.12/0.15 mm.
IPC-7525: area ratio >= 0.66 for good paste release.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" stencil_area_ratio.py BOARD.kicad_pcb
"""
import sys

import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
rows = []
for fp in board.GetFootprints():
    if fp.IsDNP():
        continue
    for pad in fp.Pads():
        if not pad.IsOnLayer(pcbnew.F_Paste):
            continue
        size = pad.GetSize(pcbnew.F_Cu)
        margin = pad.GetSolderPasteMargin(pcbnew.F_Cu)
        w = pcbnew.ToMM(min(size.x, size.y) + 2 * margin.x)
        l = pcbnew.ToMM(max(size.x, size.y) + 2 * margin.y)
        rows.append((w, l, fp.GetReference(), pad.GetNumber()))

rows.sort()
seen = set()
print("narrowest apertures per footprint (W x L mm) and area ratio at T = 0.10 / 0.12 / 0.15 mm")
for w, l, ref, num in rows:
    if ref in seen:
        continue
    seen.add(ref)
    ar = [w * l / (2 * (w + l) * t) for t in (0.10, 0.12, 0.15)]
    print(f"{ref:6} pad {num:4} {w:.3f} x {l:.3f}  AR " + " / ".join(f"{a:.2f}" for a in ar))
    if len(seen) == 12:
        break
