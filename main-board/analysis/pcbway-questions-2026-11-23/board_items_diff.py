"""Compare two .kicad_pcb files item by item, ignoring teardrop zones and zone fills: tracks, arcs,
vias, footprints (reference, position, rotation, side, value, fields), and non-teardrop zone outlines.

  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" board_items_diff.py A.kicad_pcb B.kicad_pcb
"""
import sys

import pcbnew


def items(path):
    b = pcbnew.LoadBoard(path)
    out = set()
    for t in b.GetTracks():
        c = t.GetClass()
        if c == "PCB_VIA":
            out.add(("via", t.GetPosition().x, t.GetPosition().y, t.GetWidth(pcbnew.F_Cu), t.GetDrillValue(), t.GetNetname()))
        else:
            out.add((c, t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetWidth(), t.GetLayer(), t.GetNetname()))
    for f in b.GetFootprints():
        fields = tuple(sorted((fl.GetName(), fl.GetText()) for fl in f.GetFields()))
        out.add(("fp", f.GetReference(), f.GetPosition().x, f.GetPosition().y, f.GetOrientationDegrees(),
                 f.GetLayer(), f.GetFPIDAsString(), fields))
    for z in b.Zones():
        if z.IsTeardropArea():
            continue
        o = z.Outline()
        pts = tuple((o.CVertex(i).x, o.CVertex(i).y) for i in range(o.TotalVertices()))
        out.add(("zone", z.GetZoneName(), z.GetNetname(), z.GetLayer(), z.GetAssignedPriority(), pts))
    return out


a, b = items(sys.argv[1]), items(sys.argv[2])
only_a, only_b = sorted(a - b, key=str), sorted(b - a, key=str)
print(f"{len(a)} items vs {len(b)}; only in A: {len(only_a)}, only in B: {len(only_b)}")
for x in only_a[:15]:
    print("  A:", str(x)[:220])
for x in only_b[:15]:
    print("  B:", str(x)[:220])
