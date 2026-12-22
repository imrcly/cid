"""Interactive 3D viewer for CID geometry (YACV, in the browser): rotate, hide parts, clip sections, measure.

    py -3 view3d.py                          # the assembled CID: case/parametric/out/cid_assembly.step
    py -3 view3d.py path/to/part.step ...    # any STEP files

then open http://localhost:32323.
"""
import os, sys, time
from build123d import Compound, import_step
from yacv_server import show                          # importing it starts the server on localhost:32323

ROOT = os.path.dirname(os.path.abspath(__file__))
paths = sys.argv[1:] or [os.path.join(ROOT, "case", "parametric", "out", "cid_assembly.step")]
groups = {}                                           # screw00..screw21 -> one "screws" entry
for p in paths:
    shape = import_step(p)
    parts = [(c.label, c) for c in shape.children] or [(os.path.splitext(os.path.basename(p))[0], shape)]
    for label, part in parts:
        groups.setdefault(label.rstrip("0123456789"), []).append((label, part))
objs, names = [], []
for key, members in groups.items():
    if len(members) == 1:
        names.append(members[0][0]); objs.append(members[0][1])
    else:                                             # identical instances share one STEP label, so group them
        group = Compound(children=[m for _, m in members]); group.color = members[0][1].color
        names.append("%ss (%d)" % (key, len(members))); objs.append(group)
show(*objs, names=names, vertices=False, color_edges="#303030")
print("showing:", ", ".join(names), flush=True)
while True:                                           # keep serving until the process is stopped
    time.sleep(3600)
