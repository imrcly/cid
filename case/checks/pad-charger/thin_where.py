"""Where is a part's thinnest sampled wall? py -3 -I thin_where.py <part.step> [limit_mm]"""
import sys

from augura import wall_thickness as wt
from build123d import Axis, import_step

part = import_step(sys.argv[1])
limit = float(sys.argv[2]) if len(sys.argv) > 2 else 0.8
rows = []
for i, face in enumerate(part.faces()):
    for point, inward in wt._face_sample_pairs(face):
        try:
            hits = list(part.find_intersection_points(Axis(point, inward)))
        except Exception:
            continue
        fwd = [(h - point).dot(inward) for h, _ in hits if (h - point).dot(inward) > wt._RAY_TOL]
        if fwd and min(fwd) < limit:
            rows.append((min(fwd), i, face.geom_type, tuple(round(c, 2) for c in point)))
for r in sorted(rows)[:15]:
    print("%.3f mm  face %d %s at %s" % r)
