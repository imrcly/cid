"""Board facts the routing scripts do not print: decoupling caps (value, distance from their IC's supply pin, GND vias
by the GND pad), the two edge-only pad contacts neck_check reports, the USB nets' vias, the clock and USB tracks'
spacing, and the display clock's layer changes (GND via beside each, In2 copper under its B.Cu run).
usage: py -3 probe.py BOARD.kicad_pcb  (imports Nuke_You's boardlib; set NUKE to that repo if it is not beside cid)
"""
import os
import sys

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

NUKE = os.environ.get('NUKE', os.path.join(os.path.expanduser('~'), 'Documents', 'Projects', 'Nuke_You'))
sys.path.insert(0, os.path.join(NUKE, 'kicad', 'ac', 'ac8', 'checks', 'audit-2026-11-17'))
from boardlib import find, footprints, pads_of, prop  # noqa: E402
from dump_fp import parse  # noqa: E402

root = parse(open(sys.argv[1], encoding='utf8').read())[0]
fps = footprints(root)


def kv(n):
    return {c[0]: c for c in n if isinstance(c, list)}


def net(p):
    return p[5]['net'][-1] if 'net' in p[5] else ''


vias = [(kv(v)['net'][-1], Point(float(kv(v)['at'][1]), float(kv(v)['at'][2]))) for v in find(root, 'via')]
segs = [(kv(s)['net'][-1], kv(s)['layer'][1], float(kv(s)['width'][1]),
         LineString([(float(kv(s)['start'][1]), float(kv(s)['start'][2])), (float(kv(s)['end'][1]), float(kv(s)['end'][2]))]))
        for s in find(root, 'segment')]

print('== decoupling: caps on each IC supply net, nearest first')
for ic in ('U1', 'U2', 'U3', 'U4', 'U10', 'U11', 'U13'):
    ip = pads_of(fps[ic])
    supply = {net(p) for p in ip if net(p) and net(p) != 'GND' and net(p).startswith(('+', 'VBUS', '/Power/+'))}
    rows = []
    for r, fp in fps.items():
        if not r.startswith('C'):
            continue
        cp = pads_of(fp)
        hit = [p for p in cp if net(p) in supply]
        gnd = [p for p in cp if net(p) == 'GND']
        if not hit or not gnd:
            continue
        d = min(h[3].distance(q[3]) for h in hit for q in ip if net(q) == net(h))
        gv = sorted(v.distance(gnd[0][3]) for n, v in vias if n == 'GND')
        rows.append((d, r, prop(fp, 'Value'), net(hit[0]), sum(1 for g in gv if g < 1.0), gv[0]))
    for d, r, val, n, cnt, near in sorted(rows):
        if d < 6:
            print(f'  {ic} {r} {val} on {n}: {d:.2f} mm to the pin; GND vias within 1 mm of its GND pad: {cnt} (nearest {near:.2f} mm)')

print('\n== edge-only pad contacts')
for ref, num, n in (('R21', '2', '/MCU/I2C_A_SCL'), ('U10', '17', 'GND')):
    for p in pads_of(fps[ref]):
        if p[0] != num or p[1] != 'smd':
            continue
        b = p[3].bounds
        print(f'  {ref}.{num} {n} pad x {b[0]:.3f}-{b[2]:.3f} y {b[1]:.3f}-{b[3]:.3f}')
        for sn, lay, w, g in segs:
            if sn == n and lay == 'F.Cu' and g.buffer(w / 2).intersects(p[3]):
                ends_in = [p[3].contains(Point(c)) for c in (g.coords[0], g.coords[-1])]
                ov = g.buffer(w / 2).intersection(p[3])
                print(f'    track w {w} {g.coords[0]}->{g.coords[-1]} ends inside pad {ends_in}, '
                      f'overlap {ov.area:.4f} mm2, overlap width {ov.bounds[2] - ov.bounds[0]:.3f} x {ov.bounds[3] - ov.bounds[1]:.3f}')

print('\n== USB nets: vias and track layers')
for n in sorted({s[0] for s in segs if 'D+' in s[0] or 'D-' in s[0] or s[0] in ('/MCU/Dp', '/MCU/Dm')}):
    nv = [v for m, v in vias if m == n]
    lays = sorted({s[1] for s in segs if s[0] == n})
    ln = sum(s[3].length for s in segs if s[0] == n)
    print(f'  {n}: {ln:.1f} mm on {lays}, {len(nv)} vias')

print('\n== clock and USB tracks: copper gap to other nets\' tracks on the same layer (3 W = edge gap 2 W)')
pair = {'/MCU/Dp': '/MCU/Dm', '/MCU/Dm': '/MCU/Dp', '/MCU/J1_D+': '/MCU/J1_D-', '/MCU/J1_D-': '/MCU/J1_D+',
        'Net-(U4-D+)': 'Net-(U4-D-)', 'Net-(U4-D-)': 'Net-(U4-D+)'}
SCK = ('/MCU/DISP_SCK', 'Net-(U4-P0.24)')  # the clock on both sides of its series resistor R30
for n in (*SCK, '/MCU/SWDCLK', *pair):
    close = {}
    for sn, lay, w, g in segs:
        if sn != n:
            continue
        for on, ol, ow, og in segs:
            if ol != lay or on in (n, pair.get(n)):
                continue
            gap = g.distance(og) - (w + ow) / 2
            if gap < 2 * w - 1e-6:
                run = g.intersection(og.buffer(2 * w + (w + ow) / 2)).length
                close[on] = (min(gap, close.get(on, (9, 0))[0]), close.get(on, (9, 0))[1] + run)
    print(f'  {n}: ' + (', '.join(f'{o} gap {gp:.2f} mm over {r:.1f} mm' for o, (gp, r) in sorted(close.items(), key=lambda kv_: -kv_[1][1]))
                         or 'nothing within 2 W'))

print('\n== clock layer changes: nearest GND via, and the In2 copper under each clock\'s B.Cu run')
fills = {}
for z in find(root, 'zone'):
    zn = kv(z)['net'][-1] if 'net' in kv(z) else ''
    for f in find(z, 'filled_polygon'):
        if kv(f)['layer'][1] == 'In2.Cu':
            fills.setdefault(zn, []).append(Polygon([(float(p[1]), float(p[2])) for p in find(kv(f)['pts'], 'xy')]))
fills = {zn: unary_union(ps) for zn, ps in fills.items()}
for clock in (SCK, ('/MCU/SWDCLK',)):
    for n, v in vias:
        if n in clock:
            print(f'  {n} via ({v.x:.2f},{v.y:.2f}): nearest GND via {min(v.distance(q) for m, q in vias if m == "GND"):.2f} mm')
    run = unary_union([g for sn, lay, w, g in segs if sn in clock and lay == 'B.Cu'])
    print(f'  {clock[0]} B.Cu run {run.length:.1f} mm: ' + ', '.join(
        f'over In2 {zn} {run.intersection(p).length:.1f} mm' for zn, p in fills.items() if run.intersection(p).length > 0))
