"""Dump every solder-mask opening on F.Mask and B.Mask as polygons (mm) to JSON: pads (with their mask
expansion), footprint and board graphics drawn on a mask layer, mask-layer zones, and untented vias.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" mask_dump.py BOARD.kicad_pcb OUT.json
"""
import json
import sys

import pcbnew

MAX_ERR = pcbnew.FromMM(0.001)
board = pcbnew.LoadBoard(sys.argv[1])


def polys(item, layer, clearance=0):
    buf = pcbnew.SHAPE_POLY_SET()
    item.TransformShapeToPolygon(buf, layer, clearance, MAX_ERR, pcbnew.ERROR_INSIDE)
    out = []
    for i in range(buf.OutlineCount()):
        rings = [buf.Outline(i)] + [buf.Hole(i, h) for h in range(buf.HoleCount(i))]
        out.append([[(pcbnew.ToMM(r.CPoint(j).x), pcbnew.ToMM(r.CPoint(j).y)) for j in range(r.PointCount())]
                    for r in rings])
    return out


openings = {"F.Mask": [], "B.Mask": []}
for name, layer in (("F.Mask", pcbnew.F_Mask), ("B.Mask", pcbnew.B_Mask)):
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            if pad.IsOnLayer(layer):
                exp = pad.GetSolderMaskExpansion(layer)
                openings[name] += [{"src": f"{ref}.{pad.GetNumber()}", "net": pad.GetNetname(), "poly": p}
                                   for p in polys(pad, layer, exp)]
        for g in fp.GraphicalItems():
            if g.GetLayer() == layer:
                openings[name] += [{"src": f"{ref} graphic", "net": "", "poly": p} for p in polys(g, layer)]
    for g in board.GetDrawings():
        if g.GetLayer() == layer:
            openings[name] += [{"src": "board graphic", "net": "", "poly": p} for p in polys(g, layer)]
    for z in board.Zones():
        if z.IsOnLayer(layer):
            openings[name] += [{"src": "zone", "net": "", "poly": p} for p in polys(z, layer)]
    for t in board.GetTracks():
        if t.GetClass() == "PCB_VIA" and t.IsOnLayer(layer):
            openings[name] += [{"src": f"via {t.GetNetname()}", "net": t.GetNetname(), "poly": p}
                               for p in polys(t, layer, t.GetSolderMaskExpansion())]

json.dump(openings, open(sys.argv[2], "w"))
print({k: len(v) for k, v in openings.items()})
