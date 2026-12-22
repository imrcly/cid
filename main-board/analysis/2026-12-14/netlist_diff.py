"""Nets and part fields that differ between two kicadxml netlists: netlist_diff.py OLD NEW"""
import sys
import xml.etree.ElementTree as ET


def load(p):
    r = ET.parse(p).getroot()
    nets = {n.get("name"): {f"{x.get('ref')}.{x.get('pin')}" for x in n.iter("node")} for n in r.iter("net")}
    parts = {}
    for c in r.iter("comp"):
        f = {"Value": c.findtext("value"), "Footprint": c.findtext("footprint"), "Datasheet": c.findtext("datasheet")}
        f |= {x.get("name"): x.text or "" for x in c.iter("field")}
        f |= {"[" + x.get("name") + "]": x.get("value") or "" for x in c.iter("property")
              if x.get("name") in ("exclude_from_bom", "exclude_from_pos_files", "dnp", "exclude_from_board")}
        parts[c.get("ref")] = f
    return nets, parts


(na, pa), (nb, pb) = load(sys.argv[1]), load(sys.argv[2])
print(f"nets {len(na)} -> {len(nb)}, parts {len(pa)} -> {len(pb)}")
for n in sorted(set(na) | set(nb)):
    if na.get(n) != nb.get(n):
        a, b = na.get(n, set()), nb.get(n, set())
        print(f"net {n}{' (new)' if n not in na else ' (gone)' if n not in nb else ''}: +{sorted(b - a)} -{sorted(a - b)}")
for r in sorted(set(pa) | set(pb)):
    a, b = pa.get(r, {}), pb.get(r, {})
    for k in sorted(set(a) | set(b)):
        if a.get(k) != b.get(k) and (a.get(k) or b.get(k)):
            print(f"{r} {k}: {a.get(k)!r} -> {b.get(k)!r}")
