"""Solder-mask webs narrower than WEB mm between separate mask openings (PCBWay green-mask limit 0.19 mm).

Method: union the openings, close them at WEB (round buffer +WEB/2 then -WEB/2); every region the closing
adds that touches two or more separate openings is a web under WEB. Its width is the shortest distance
between those openings. Notches inside one opening are not webs and are skipped.

usage: py -3 mask_webs.py mask_openings.json [WEB_MM]
"""
import json
import sys
from collections import defaultdict

from shapely.geometry import Polygon
from shapely.ops import unary_union

data = json.load(open(sys.argv[1]))
web = float(sys.argv[2]) if len(sys.argv) > 2 else 0.19

for layer, items in data.items():
    shapes = [(it["src"], it["net"], Polygon(it["poly"][0], it["poly"][1:]).buffer(0)) for it in items]
    merged = unary_union([s for _, _, s in shapes])
    comps = list(getattr(merged, "geoms", [merged]))
    members = defaultdict(list)  # component index -> openings in it
    for src, net, s in shapes:
        members[next(i for i, c in enumerate(comps) if c.intersects(s))].append((src, net, s))
    closed = merged.buffer(web / 2, join_style="round").buffer(-web / 2, join_style="round")
    added = closed.difference(merged)
    found = []
    for region in getattr(added, "geoms", [added]):
        if region.area < 1e-6:
            continue
        touching = [i for i, c in enumerate(comps) if region.distance(c) < 1e-4]
        if len(touching) < 2:
            continue
        # narrowest gap between any two openings on either side of the web
        best = None
        for a in touching:
            for b in touching:
                if a < b:
                    for sa, na, ga in members[a]:
                        for sb, nb, gb in members[b]:
                            d = ga.distance(gb)
                            if d < web and (best is None or d < best[0]):
                                best = (d, sa, sb, na, nb)
        if best:
            c = region.centroid
            found.append((*best, c.x, c.y))
    found.sort(key=lambda f: (f[1].split(".")[0], f[0]))
    print(f"{layer}: {len(items)} openings, {len(found)} webs under {web} mm")
    by_part = defaultdict(list)
    for d, sa, sb, na, nb, x, y in found:
        by_part[sa.split(".")[0] if sa.split(".")[0] == sb.split(".")[0] else f"{sa} / {sb}"].append((d, sa, sb, na == nb, x, y))
    for part, ws in by_part.items():
        dmin = min(w[0] for w in ws)
        same = sum(w[3] for w in ws)
        print(f"  {part:12} {len(ws):3} webs, narrowest {dmin:.3f} mm ({same} between same-net pads)"
              f"  e.g. {ws[0][1]}-{ws[0][2]} @ ({ws[0][4]:.2f}, {ws[0][5]:.2f})")
