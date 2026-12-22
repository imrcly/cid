"""Print the bounding box of STEP files (build123d import), in the file's own mm coordinates.

usage: py -3 step_bbox.py FILE.step [...]
"""
import sys

from build123d import import_step

for path in sys.argv[1:]:
    shape = import_step(path)
    bb = shape.bounding_box()
    print(f"{path}: x {bb.min.X:.3f}..{bb.max.X:.3f}  y {bb.min.Y:.3f}..{bb.max.Y:.3f}  z {bb.min.Z:.3f}..{bb.max.Z:.3f}"
          f"  (size {bb.size.X:.3f} x {bb.size.Y:.3f} x {bb.size.Z:.3f})")
