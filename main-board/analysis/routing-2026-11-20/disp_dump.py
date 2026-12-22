"""Display bus copper as numbers: each DISP_* net's tracks and vias, the U4/J5/R28/Q1 pads on those nets, and the
U4 pads and vias of other nets within 1 mm of a display via.
usage: py -3 disp_dump.py BOARD.kicad_pcb
"""
import os
import sys

from shapely.geometry import Point

NUKE = os.environ.get('NUKE', os.path.join(os.path.expanduser('~'), 'Documents', 'Projects', 'Nuke_You'))
sys.path.insert(0, os.path.join(NUKE, 'kicad', 'ac', 'ac8', 'checks', 'audit-2026-11-17'))
from boardlib import find, footprints, pads_of  # noqa: E402
from dump_fp import parse  # noqa: E402

root = parse(open(sys.argv[1], encoding='utf8').read())[0]
fps = footprints(root)


def kv(n):
    return {c[0]: c for c in n if isinstance(c, list)}


def net(p):
    return p[5]['net'][-1] if 'net' in p[5] else ''


def xy(n, k):
    return float(kv(n)[k][1]), float(kv(n)[k][2])


nets = sorted({kv(s)['net'][-1] for s in find(root, 'segment') if 'DISP' in kv(s)['net'][-1]})
vias = [(kv(v)['net'][-1], xy(v, 'at'), float(kv(v)['size'][1])) for v in find(root, 'via')]
for n in nets:
    print(f'== {n}')
    for s in find(root, 'segment'):
        if kv(s)['net'][-1] == n:
            (a, b), (c, d) = xy(s, 'start'), xy(s, 'end')
            print(f'  seg {kv(s)["layer"][1]:5} w {kv(s)["width"][1]} ({a:.3f},{b:.3f})->({c:.3f},{d:.3f})')
    for vn, (x, y), sz in vias:
        if vn == n:
            print(f'  via ({x:.3f},{y:.3f}) {sz}')
    for ref, fp in fps.items():
        for p in pads_of(fp):
            if net(p) == n:
                c, b = p[3].centroid, p[3].bounds
                print(f'  pad {ref}.{p[0]} {p[1]} ({c.x:.3f},{c.y:.3f}) {b[2] - b[0]:.2f}x{b[3] - b[1]:.2f} {p[4]}')

print('\n== U4 pads (number, net, centre, size)')
for p in sorted(pads_of(fps['U4']), key=lambda p: (round(p[3].centroid.y, 1), p[3].centroid.x)):
    c, b = p[3].centroid, p[3].bounds
    print(f'  U4.{p[0]:4} {net(p):28} ({c.x:.3f},{c.y:.3f}) {b[2] - b[0]:.2f}x{b[3] - b[1]:.2f}')

print('\n== other-net vias within 1.5 mm of a display via')
for n in nets:
    for vn, (x, y), _ in vias:
        if vn != n:
            continue
        for on, (ox, oy), _ in vias:
            d = Point(x, y).distance(Point(ox, oy))
            if on != n and d < 1.5:
                print(f'  {n} via ({x:.2f},{y:.2f}) - {on} via ({ox:.2f},{oy:.2f}) {d:.2f} mm')
