"""Compare a board footprint with its library copy item by item (pads, graphics, fields, attributes, models).
KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fp_vs_lib.py board.kicad_pcb REF LIBRARY_DIR.pretty
"""
import sys

import pcbnew

board_path, ref, lib_dir = sys.argv[1:4]
board = pcbnew.LoadBoard(board_path)
fp = board.FindFootprintByReference(ref)
name = fp.GetFPID().GetLibItemName().wx_str()
lib = pcbnew.FootprintLoad(lib_dir, name)
mm = pcbnew.ToMM


def describe(f):
    out = [f"attrs {f.GetAttributes()} layer {f.GetLayerName()}"]
    for p in sorted(f.Pads(), key=lambda p: p.GetNumber()):
        pos = p.GetFPRelativePosition()
        out.append(f"pad {p.GetNumber()} {mm(pos.x):.3f},{mm(pos.y):.3f} size {mm(p.GetSizeX()):.3f}x{mm(p.GetSizeY()):.3f}"
                   f" layers {p.GetLayerSet().Seq().size()} mask_margin {p.GetLocalSolderMaskMargin()} shape {p.GetShape()}")
    for g in f.GraphicalItems():
        out.append(f"graphic {g.GetClass()} layer {g.GetLayerName()}")
    for fld in f.GetFields():
        out.append(f"field {fld.GetName()}={fld.GetText()!r} visible {fld.IsVisible()} layer {fld.GetLayerName()}")
    for m in f.Models():
        out.append(f"model {m.m_Filename}")
    return out


a, b = describe(fp), describe(lib)
print(f"{ref} vs {lib_dir}:{name}")
for line in sorted(set(a) - set(b)):
    print("  board only:", line)
for line in sorted(set(b) - set(a)):
    print("  lib only:  ", line)
