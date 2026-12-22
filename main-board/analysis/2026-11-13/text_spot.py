"""Find places on the bottom silkscreen where a text box of W x H mm clears every via, hole, bottom-side
pad, bottom silkscreen item and the board edge by CLEAR mm. KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" text_spot.py board.kicad_pcb W H CLEAR
Prints the best candidate centres for horizontal (0 deg) and vertical (90 deg) text, most clearance first.
"""
import sys

import pcbnew

board_path, w, h, clear = sys.argv[1], *map(float, sys.argv[2:5])
b = pcbnew.LoadBoard(board_path)
mm = pcbnew.ToMM
edge = b.GetBoardEdgesBoundingBox()
ex0, ey0, ex1, ey1 = mm(edge.GetLeft()), mm(edge.GetTop()), mm(edge.GetRight()), mm(edge.GetBottom())

boxes = []  # obstacle rectangles (x0, y0, x1, y1) in mm
for t in b.GetTracks():
    if t.GetClass() == "PCB_VIA":
        r = mm(t.GetWidth(pcbnew.F_Cu)) / 2
        p = t.GetPosition()
        boxes.append((mm(p.x) - r, mm(p.y) - r, mm(p.x) + r, mm(p.y) + r))
for fp in b.GetFootprints():
    for p in fp.Pads():
        if p.IsOnLayer(pcbnew.B_Cu) or p.GetDrillSize().x > 0:
            bb = p.GetBoundingBox()
            boxes.append((mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom())))
for d in b.GetDrawings():
    if d.GetLayer() == pcbnew.B_SilkS:
        bb = d.GetBoundingBox()
        boxes.append((mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom())))


def gap(x0, y0, x1, y1):
    """Smallest distance from the box to any obstacle or the board edge (negative = overlap)."""
    best = min(x0 - ex0, y0 - ey0, ex1 - x1, ey1 - y1) - 0.6  # keep 0.6 mm more from the routed edge
    for a0, b0, a1, b1 in boxes:
        dx = max(a0 - x1, x0 - a1, 0)
        dy = max(b0 - y1, y0 - b1, 0)
        d = (dx * dx + dy * dy) ** 0.5 if (dx or dy) else -1
        best = min(best, d)
    return best


for angle, bw, bh in ((0, w, h), (90, h, w)):
    found = []
    y = ey0
    while y <= ey1:
        x = ex0
        while x <= ex1:
            g = gap(x - bw / 2, y - bh / 2, x + bw / 2, y + bh / 2)
            if g >= clear:
                found.append((g, x, y))
            x += 0.25
        y += 0.25
    found.sort(reverse=True)
    print(f"{angle} deg: {len(found)} spots; best: " + ", ".join(f"({x:.2f}, {y:.2f}) gap {g:.2f}" for g, x, y in found[:6]))
