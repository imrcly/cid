"""Dump the comparable details of a board footprint and its library copy side by side (pads with clearance and
mask margins, graphics with geometry, models, attributes, descr/tags). KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fp_detail.py board.kicad_pcb REF LIBRARY_DIR.pretty
"""
import sys

import pcbnew

board_path, ref, lib_dir = sys.argv[1:4]
b = pcbnew.LoadBoard(board_path)
fp = b.FindFootprintByReference(ref)
lib = pcbnew.FootprintLoad(lib_dir, fp.GetFPID().GetLibItemName().wx_str())
mm = pcbnew.ToMM


def opt(v):
    return None if v is None else (mm(v) if isinstance(v, int) else v)


def detail(f):
    rows = [f"attrs={f.GetAttributes()} descr={f.GetLibDescription()!r} tags={f.GetKeywords()!r}",
            f"clearance={opt(f.GetLocalClearance())} mask={opt(f.GetLocalSolderMaskMargin())} "
            f"paste={opt(f.GetLocalSolderPasteMargin())} zoneconn={f.GetLocalZoneConnection()}"]
    for p in f.Pads():
        pos = p.GetFPRelativePosition()
        rows.append(f"pad '{p.GetNumber()}' {mm(pos.x):.3f},{mm(pos.y):.3f} {mm(p.GetSizeX()):.3f}x{mm(p.GetSizeY()):.3f} "
                    f"clear={opt(p.GetLocalClearance())} mask={opt(p.GetLocalSolderMaskMargin())} "
                    f"layers={[pcbnew.LayerName(l) for l in p.GetLayerSet().Seq()]}")
    for g in f.GraphicalItems():
        if g.GetClass() == "PCB_SHAPE":
            s = g.GetStart() - f.GetPosition()
            rows.append(f"shape {g.GetShapeStr()} {g.GetLayerName()} start {mm(s.x):.3f},{mm(s.y):.3f} "
                        f"r={mm(g.GetRadius()) if g.GetShapeStr() == 'Circle' else ''} w={mm(g.GetWidth()):.3f} fill={g.IsSolidFill()}")
    for m in f.Models():
        rows.append(f"model {m.m_Filename}")
    return rows


a, l = detail(fp), detail(lib)
for row in a:
    print(("  " if row in l else "B ") + row)
for row in l:
    if row not in a:
        print("L " + row)
