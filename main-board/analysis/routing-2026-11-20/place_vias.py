"""Plan the GND and power vias the routing recheck calls for, on the saved board:
  - each decoupling capacitor (one pad on GND, the other on a power net) gets GND vias until two sit within 1 mm
    of its GND pad, each joined to that pad by a 0.3 mm F.Cu track;
  - each single via where a power net changes layer gets a second via beside it, joined on F.Cu and B.Cu.
A spot is used only where via and joining tracks keep CLR from other nets' copper on F.Cu and B.Cu, the hole keeps
HOLE from every other hole, the via stays out of keepouts, other footprints' courtyards and 0.5 mm of the edge.
usage: py -3 place_vias.py BOARD.kicad_pcb  -> prints the plan as JSON lines (kind, net, coordinates)
"""
import json
import math
import os
import re
import sys

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

NUKE = os.environ.get('NUKE', os.path.join(os.path.expanduser('~'), 'Documents', 'Projects', 'Nuke_You'))
sys.path.insert(0, os.path.join(NUKE, 'kicad', 'ac', 'ac8', 'checks', 'audit-2026-11-17'))
from boardlib import find, footprints, layer_geoms, pads_of  # noqa: E402
from dump_fp import parse  # noqa: E402

VIA, DRILL = 0.45, 0.25
CLR = 0.2          # copper gap kept to other nets (board rule 0.1; doubled for margin)
HOLE = 0.3         # hole edge to hole edge (PCBWay floor 0.279)
TW = 0.3           # joining track width
POWER = re.compile(r'^(\+3V3|\+3V3_LASER|VBUS|/Power/\+SYS|\+BATT|Net-\(U4-VBUS\)|/MCU/\+3V3_DISP)$')
CU = ('F.Cu', 'B.Cu')

root = parse(open(sys.argv[1], encoding='utf8').read())[0]
fps = footprints(root)


def kv(n):
    return {c[0]: c for c in n if isinstance(c, list)}


def xy(n):
    return float(n[1]), float(n[2])


def net(p):
    return p[5]['net'][-1] if 'net' in p[5] else ''


copper = {l: [] for l in CU}   # (net, geometry)
holes = []                     # (centre, drill radius)
for s in find(root, 'segment'):
    d = kv(s)
    if d['layer'][1] in CU:
        copper[d['layer'][1]].append((d['net'][-1], LineString([xy(d['start']), xy(d['end'])]).buffer(float(d['width'][1]) / 2)))
vias = []
for v in find(root, 'via'):
    d = kv(v)
    c = Point(xy(d['at']))
    vias.append((d['net'][-1], c))
    holes.append((c, float(d['drill'][1]) / 2))
    for l in CU:
        copper[l].append((d['net'][-1], c.buffer(float(d['size'][1]) / 2)))
courts = {}
for ref, fp in fps.items():
    for num, kind, shape, poly, layers, d in pads_of(fp):
        for l in CU:
            if l in layers or '*.Cu' in layers:
                copper[l].append((net((num, kind, shape, poly, layers, d)), poly))
        if 'drill' in d:
            holes.append((poly.centroid, float(d['drill'][1]) / 2))
    g = [geo for ly, geo, w in layer_geoms(fp, 'F.CrtYd') + layer_geoms(fp, 'B.CrtYd')]
    if g:
        courts[ref] = unary_union(g).convex_hull
keepouts = [Polygon([xy(p) for p in find(kv(kv(z)['polygon'])['pts'], 'xy')]) for z in find(root, 'zone') if 'keepout' in kv(z)]
edge_parts = [LineString([xy(kv(g)['start']), xy(kv(g)['end'])]) for g in find(root, 'gr_line') if kv(g)['layer'][1] == 'Edge.Cuts']
for g in find(root, 'gr_rect'):
    if kv(g)['layer'][1] == 'Edge.Cuts':
        (x0, y0), (x1, y1) = xy(kv(g)['start']), xy(kv(g)['end'])
        edge_parts.append(LineString([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]))
edges = unary_union(edge_parts)
inside = edges.convex_hull
assert inside.area > 0, 'no board outline read'


def clear(n, geo, layers, own=()):
    """True when geometry of net n keeps CLR from every other net's copper on the given layers."""
    return all(not geo.intersects(g.buffer(CLR)) for l in layers for m, g in copper[l] if m != n and id(g) not in own)


def via_ok(n, c, own_ref):
    if not inside.contains(c) or c.distance(edges) < 0.5 + VIA / 2:
        return False
    if any(k.contains(c) for k in keepouts) or any(r != own_ref and h.contains(c) for r, h in courts.items()):
        return False
    if any(c.distance(h) < DRILL / 2 + r + HOLE for h, r in holes):
        return False
    return clear(n, c.buffer(VIA / 2), CU)


def add(n, c, layers):
    holes.append((c, DRILL / 2))
    for l in CU:
        copper[l].append((n, c.buffer(VIA / 2)))
    vias.append((n, c))


def ring(c0, rmin, rmax, away=None):
    """Candidate points round c0, nearest first; those facing away from 'away' first."""
    pts = []
    for r in [rmin + 0.05 * i for i in range(int((rmax - rmin) / 0.05) + 1)]:
        for a in range(0, 360, 10):
            p = Point(c0.x + r * math.cos(math.radians(a)), c0.y + r * math.sin(math.radians(a)))
            pts.append((r - (p.distance(away) * 0.2 if away else 0), p))
    return [p for _, p in sorted(pts, key=lambda t: t[0])]


plan = []
for ref in sorted(fps, key=lambda r: (len(r), r)):
    if not ref.startswith('C'):
        continue
    pp = pads_of(fps[ref])
    g = [p for p in pp if net(p) == 'GND']
    pw = [p for p in pp if POWER.match(net(p))]
    if not g or not pw:
        continue
    gpad = g[0][3]
    have = sum(1 for n, c in vias if n == 'GND' and c.distance(gpad) < 1.0)
    for p in ring(gpad.centroid, 0.55, 1.2, away=pw[0][3].centroid):
        if have >= 2:
            break
        if p.distance(gpad) >= 1.0 or p.distance(gpad) < VIA / 2 + 0.1:
            continue
        track = LineString([gpad.centroid, p]).buffer(TW / 2)
        if via_ok('GND', p, ref) and clear('GND', track, ('F.Cu',)):
            add('GND', p, CU)
            copper['F.Cu'].append(('GND', track))
            plan.append(dict(kind='decoupling', cap=ref, net='GND', via=[round(p.x, 3), round(p.y, 3)],
                             track=dict(layer='F.Cu', a=[round(gpad.centroid.x, 3), round(gpad.centroid.y, 3)],
                                        b=[round(p.x, 3), round(p.y, 3)], w=TW)))
            have += 1
    if have < 2:
        plan.append(dict(kind='decoupling', cap=ref, net='GND', unplaced=2 - have))

for n in ('VBUS', '/Power/+SYS'):
    for vn, c in [v for v in vias if v[0] == n]:
        if any(m == n and o.distance(c) < 1.3 and o is not c for m, o in vias):
            continue  # already paired
        for p in ring(c, 0.7, 1.3):
            link = LineString([c, p]).buffer(TW / 2)
            if via_ok(n, p, None) and clear(n, link, CU):
                add(n, p, CU)
                for l in CU:
                    copper[l].append((n, link))
                plan.append(dict(kind='power-pair', net=n, via=[round(p.x, 3), round(p.y, 3)],
                                 tracks=[dict(layer=l, a=[round(c.x, 3), round(c.y, 3)], b=[round(p.x, 3), round(p.y, 3)], w=TW)
                                         for l in CU]))
                break
        else:
            plan.append(dict(kind='power-pair', net=n, at=[round(c.x, 3), round(c.y, 3)], unplaced=1))

for item in plan:
    print(json.dumps(item))
