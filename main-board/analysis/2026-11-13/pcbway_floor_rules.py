"""Set a copied .kicad_pro's board rules to the carrier_r9 PCBWay floor (vault: KiCad PCBWay board base).

usage: pcbway_floor_rules.py <copy>.kicad_pro   -- edits the copy in place; never point it at the real project
"""
import json
import sys

FLOOR = {  # carrier_r9.kicad_pro board.design_settings.rules, vault note re-read 2026-11-13
    "min_clearance": 0.0508, "min_connection": 0.1, "min_copper_edge_clearance": 0.35,
    "min_hole_clearance": 0.1778, "min_hole_to_hole": 0.2794, "min_through_hole_diameter": 0.2,
    "min_track_width": 0.127, "min_via_annular_width": 0.0762, "min_via_diameter": 0.303,
    "min_resolved_spokes": 2,
}

path = sys.argv[1]
assert "analysis" in path.replace("\\", "/"), "only edit the throwaway copy under analysis/"
with open(path, encoding="utf-8") as f:
    pro = json.load(f)
rules = pro["board"]["design_settings"]["rules"]
for k, v in FLOOR.items():
    print(f"{k}: {rules.get(k)} -> {v}")
    rules[k] = v
with open(path, "w", encoding="utf-8") as f:
    json.dump(pro, f, indent=2)
