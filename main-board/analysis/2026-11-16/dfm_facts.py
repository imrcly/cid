"""As-built DFM facts for pcb-build-notes: J1 footprint, fiducials (and their pad property), mounting holes,
netclass via, and each part's courtyard distance to the board outline (closest first).

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" dfm_facts.py BOARD.kicad_pcb
"""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
fps = {f.GetReference(): f for f in b.GetFootprints()}
print("J1:", fps["J1"].GetFPIDAsString())
for r in sorted(k for k in fps if k.startswith("FID")):
    pad = fps[r].Pads()[0]
    print(f"{r}: global fiducial={pad.GetProperty() == pcbnew.PAD_PROP_FIDUCIAL_GLBL}")
for r in sorted(k for k in fps if k.startswith("H")):
    print(f"{r}:", fps[r].GetFPIDAsString(), [round(pcbnew.ToMM(p.GetDrillSize().x), 2) for p in fps[r].Pads()])
nc = b.GetDesignSettings().m_NetSettings.GetDefaultNetclass()
print(f"default netclass via: {pcbnew.ToMM(nc.GetViaDiameter()):.2f}/{pcbnew.ToMM(nc.GetViaDrill()):.2f}")
edge = b.GetBoardEdgesBoundingBox()
x0, y0, x1, y1 = (pcbnew.ToMM(v) for v in (edge.GetLeft(), edge.GetTop(), edge.GetRight(), edge.GetBottom()))
rows = []
for r, f in fps.items():
    if r.startswith("FID"):
        continue
    if r.startswith("H"):  # a mounting hole: its drill edge, not a courtyard
        p = f.GetPosition()
        rad = pcbnew.ToMM(f.Pads()[0].GetDrillSize().x) / 2
        cx, cy = pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)
        rows.append((min(cx - x0, cy - y0, x1 - cx, y1 - cy) - rad, r + " hole"))
        continue
    bb = f.GetCourtyard(pcbnew.F_CrtYd).BBox() if f.GetCourtyard(pcbnew.F_CrtYd).OutlineCount() else f.GetBoundingBox(False)
    l, t, rr, bt = (pcbnew.ToMM(v) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()))
    rows.append((min(l - x0, t - y0, x1 - rr, y1 - bt), r))
print(f"outline bbox {x1 - x0:.2f} x {y1 - y0:.2f} mm; courtyards closest to the edge:")
for d, r in sorted(rows)[:8]:
    print(f"  {r:5} {d:6.2f} mm")
