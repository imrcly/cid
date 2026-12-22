"""For given Y positions along the board's right edge, report the free gap from the board edge (X 38) to the
case at a range of heights, and which case part closes it. Run from the repo root.

usage: py -3 edge_pinch.py Y [Y ...]
"""
import sys

from build123d import Box, Pos, import_step

parts = {n: import_step(f"case/parametric/out/{n}.step") for n in ("cid_base", "cid_top", "cid_bracket")}
for y in map(float, sys.argv[1:]):
    print(f"Y {y}:")
    for z in (3, 6, 9, 12, 14, 15.5, 17, 19, 21, 23, 25):
        bar = Pos(38.0 + 5.0, y, z) * Box(10.0, 0.4, 0.4)
        hits = []
        for n, s in parts.items():
            cut = s & bar
            if cut is not None and cut.volume > 1e-6:
                hits.append((cut.bounding_box().min.X, n))
        x, n = min(hits) if hits else (None, "")
        print(f"   Z {z:5.1f}: " + (f"gap {x - 38.0:5.2f} mm to {n}" if x else "open 10 mm"))
