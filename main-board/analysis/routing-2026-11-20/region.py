"""List the copper in a box: tracks per layer, vias, and pads on the given layers, with nets.
usage: py -3 region.py BOARD.kicad_pcb X0,Y0,X1,Y1 LAYER [LAYER ...]
"""
import os
import sys

from shapely.geometry import LineString, Point, box

NUKE = os.environ.get('NUKE', os.path.join(os.path.expanduser('~'), 'Documents', 'Projects', 'Nuke_You'))
sys.path.insert(0, os.path.join(NUKE, 'kicad', 'ac', 'ac8', 'checks', 'audit-2026-11-17'))
from boardlib import find, footprints, pads_of  # noqa: E402
from dump_fp import parse  # noqa: E402

root = parse(open(sys.argv[1], encoding='utf8').read())[0]
win = box(*(float(v) for v in sys.argv[2].split(',')))
layers = sys.argv[3:]


def kv(n):
    return {c[0]: c for c in n if isinstance(c, list)}


def xy(n, k):
    return float(kv(n)[k][1]), float(kv(n)[k][2])


for s in find(root, 'segment'):
    d = kv(s)
    g = LineString([xy(s, 'start'), xy(s, 'end')])
    if d['layer'][1] in layers and g.intersects(win):
        (a, b), (c, e) = g.coords
        print(f'seg {d["layer"][1]:6} {d["net"][-1]:24} w {d["width"][1]} ({a:.3f},{b:.3f})->({c:.3f},{e:.3f})')
for v in find(root, 'via'):
    p = Point(xy(v, 'at'))
    if win.contains(p):
        print(f'via {kv(v)["net"][-1]:31} ({p.x:.3f},{p.y:.3f}) {kv(v)["size"][1]}')
for ref, fp in footprints(root).items():
    for p in pads_of(fp):
        if p[3].intersects(win) and any(l in layers or l == '*.Cu' for l in p[4]):
            b = p[3].bounds
            net = p[5]['net'][-1] if 'net' in p[5] else ''
            print(f'pad {ref}.{p[0]:4} {net:24} x {b[0]:.3f}-{b[2]:.3f} y {b[1]:.3f}-{b[3]:.3f}')
