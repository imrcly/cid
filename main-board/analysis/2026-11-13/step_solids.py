"""List every solid in a STEP file with its bounding box (build123d), to find pads and pin-1 marks.

usage: py -3 step_solids.py FILE.step [--near X Y R]   (--near: only solids whose centre is within R mm of X,Y in the XY plane)
"""
import sys

from build123d import import_step

path = sys.argv[1]
near = None
if "--near" in sys.argv:
    i = sys.argv.index("--near")
    near = tuple(float(v) for v in sys.argv[i + 1:i + 4])
shape = import_step(path)
solids = shape.solids()
print(f"{len(solids)} solids")
for n, s in enumerate(solids):
    bb = s.bounding_box()
    c = bb.center()
    if near and (c.X - near[0]) ** 2 + (c.Y - near[1]) ** 2 > near[2] ** 2:
        continue
    print(f"{n:3} x {bb.min.X:8.3f}..{bb.max.X:8.3f}  y {bb.min.Y:8.3f}..{bb.max.Y:8.3f}  z {bb.min.Z:7.3f}..{bb.max.Z:7.3f}"
          f"  vol {s.volume:.4f}")
