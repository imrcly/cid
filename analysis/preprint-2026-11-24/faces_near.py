"""List the faces of a STEP within r of a point: type, area, bbox — to name a preprint_check flag."""
import sys
from build123d import *

step, x, y, z, r = sys.argv[1], *map(float, sys.argv[2:6])
shape = import_step(step)
p = Vector(x, y, z)
for f in shape.faces():
    b = f.bounding_box()
    if all(lo - r <= v <= hi + r for v, lo, hi in zip((x, y, z), (b.min.X, b.min.Y, b.min.Z), (b.max.X, b.max.Y, b.max.Z))):
        if f.distance_to(p) <= r:
            print("%-10s area %7.3f  x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f" % (
                f.geom_type.name if hasattr(f.geom_type, "name") else f.geom_type, f.area,
                b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z))
