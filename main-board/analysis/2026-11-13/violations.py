"""Print every ERC/DRC violation from kicad-cli JSON reports: severity, type, description, items."""
import json
import sys

for path in sys.argv[1:]:
    with open(path, encoding="utf-8") as f:
        rep = json.load(f)
    print(f"=== {path}")
    groups = [("", rep.get("violations", []))]
    groups += [(s.get("path", ""), s.get("violations", [])) for s in rep.get("sheets", [])]
    groups += [("unconnected", rep.get("unconnected_items", [])), ("parity", rep.get("schematic_parity", []))]
    for where, vs in groups:
        for v in vs:
            print(f"[{v.get('severity')}] {v.get('type')} {where}: {v.get('description')}"
                  f"{' (excluded)' if v.get('excluded') else ''}")
            for it in v.get("items", []):
                pos = it.get("pos", {})
                print(f"    - {it.get('description')} @ ({pos.get('x')}, {pos.get('y')})")
