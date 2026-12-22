"""Bring a board's footprints in line with the schematic netlist, like pcbnew's Update PCB from Schematic
does for fields: Value, every symbol field, the symbol path and the DNP flag. KiCad's own pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" board_sync.py board.kicad_pcb netlist.xml [--apply]
Without --apply it only prints what would change.
"""
import sys
import xml.etree.ElementTree as ET

import pcbnew

board_path, xml_path = sys.argv[1:3]
apply = "--apply" in sys.argv
SKIP = {"Reference", "Value", "Footprint"}

comps = {}
for c in ET.parse(xml_path).getroot().iter("comp"):
    fields = {f.get("name"): (f.text or "") for f in c.find("fields")}
    path = c.find("sheetpath").get("tstamps") + c.findtext("tstamps")
    dnp = any(p.get("name") == "dnp" for p in c.iter("property"))
    comps[c.get("ref")] = dict(value=c.findtext("value"), fields=fields, path=path, dnp=dnp)

board = pcbnew.LoadBoard(board_path)
changes = 0
seen = set()
for fp in board.GetFootprints():
    ref = fp.GetReference()
    c = comps.get(ref)
    if c is None:
        print(f"{ref}: on the board, not in the schematic")
        continue
    seen.add(ref)
    if fp.GetValue() != c["value"]:
        print(f"{ref}: Value {fp.GetValue()!r} -> {c['value']!r}")
        changes += 1
        if apply:
            fp.SetValue(c["value"])
    for name, val in c["fields"].items():
        if name in SKIP:
            continue
        field = fp.GetField(name)
        cur = field.GetText() if field else None
        if cur != val:
            print(f"{ref}: {name} {cur!r} -> {val!r}")
            changes += 1
            if apply:
                if field is None:
                    # a new field goes on the footprint hidden, like pcbnew's update does
                    field = pcbnew.PCB_FIELD(fp, fp.GetNextFieldOrdinal(), name)
                    field.SetVisible(False)
                    field.SetLayer(pcbnew.F_Fab if fp.GetLayer() == pcbnew.F_Cu else pcbnew.B_Fab)
                    field.SetPosition(fp.GetPosition())
                    fp.Add(field)
                field.SetText(val)
    if fp.GetPath().AsString() != c["path"]:
        print(f"{ref}: path {fp.GetPath().AsString()} -> {c['path']}")
        changes += 1
        if apply:
            fp.SetPath(pcbnew.KIID_PATH(c["path"]))
    if fp.IsDNP() != c["dnp"]:
        print(f"{ref}: DNP {fp.IsDNP()} -> {c['dnp']}")
        changes += 1
        if apply:
            fp.SetDNP(c["dnp"])
for ref in sorted(set(comps) - seen):
    print(f"{ref}: in the schematic, not on the board")
print(f"{changes} change(s){' applied' if apply else ' (dry run)'}")
if apply:
    pcbnew.SaveBoard(board_path, board)
