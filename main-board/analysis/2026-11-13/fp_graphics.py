"""Print a board footprint's graphic items in footprint-local mm (layer, shape, start/end), to read its body
outline and orientation. KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fp_graphics.py board.kicad_pcb REF [LAYER ...]
"""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
fp = b.FindFootprintByReference(sys.argv[2])
layers = set(sys.argv[3:])
mm = pcbnew.ToMM
inv = -fp.GetOrientation()
for g in fp.GraphicalItems():
    if g.GetClass() != "PCB_SHAPE" or (layers and g.GetLayerName() not in layers):
        continue
    s, e = g.GetStart() - fp.GetPosition(), g.GetEnd() - fp.GetPosition()
    s.Rotate(inv) if hasattr(s, "Rotate") else None
    e.Rotate(inv) if hasattr(e, "Rotate") else None
    print(f"{g.GetLayerName():12} {g.GetShapeStr():8} ({mm(s.x):6.2f},{mm(s.y):6.2f}) -> ({mm(e.x):6.2f},{mm(e.y):6.2f})")
for t in fp.GraphicalItems():
    if t.GetClass() in ("PCB_TEXT",):
        print("text", t.GetText(), t.GetLayerName())
print(f"board position ({mm(fp.GetPosition().x):.2f}, {mm(fp.GetPosition().y):.2f}) rot {fp.GetOrientationDegrees()}")
