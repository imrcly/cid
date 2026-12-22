"""Per-symbol BOM and pin->net map from a kicad-cli KiCad-XML netlist.

usage: netlist_bom.py main-board.xml [REF ...]
  no refs: print every component (ref, value, footprint, MPN, maker, DigiKey PN, DNP)
  refs:    print each pin of those components with its net
"""
import sys
import xml.etree.ElementTree as ET

root = ET.parse(sys.argv[1]).getroot()
comps = {}
for c in root.iter("comp"):
    f = {x.get("name"): (x.text or "") for x in c.iter("field")}
    props = {p.get("name"): p.get("value") for p in c.iter("property")}
    comps[c.get("ref")] = dict(
        value=c.findtext("value", ""), fp=c.findtext("footprint", ""),
        mpn=f.get("Manufacturer_Part_Number", ""), mfr=f.get("Manufacturer_Name", ""),
        dk=f.get("DigiKey", ""), dnp="dnp" in props or "exclude_from_bom" in props,
        ds=f.get("Datasheet", c.findtext("datasheet", "")))

pins = {}
for n in root.iter("net"):
    for node in n.iter("node"):
        pins.setdefault(node.get("ref"), []).append((node.get("pin"), node.get("pinfunction", ""), n.get("name")))

refs = sys.argv[2:]
if not refs:
    for r in sorted(comps, key=lambda s: (s.rstrip("0123456789"), int("0" + s[len(s.rstrip("0123456789")):]))):
        c = comps[r]
        print(f"{r:6} {'DNP ' if c['dnp'] else '    '}{c['value'][:28]:28} {c['fp'].split(':')[-1][:34]:34} {c['mpn']:26} {c['mfr'][:14]:14} {c['dk']}")
else:
    for r in refs:
        c = comps.get(r, {})
        print(f"{r} {c.get('value')} {c.get('mpn')} {'DNP' if c.get('dnp') else ''}")
        for p, fn, net in sorted(pins.get(r, []), key=lambda t: (len(t[0]), t[0])):
            print(f"    {p:>3} {fn[:16]:16} {net}")
