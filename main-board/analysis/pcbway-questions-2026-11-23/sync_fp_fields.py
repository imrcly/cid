"""Make every board footprint's fields match its schematic symbol, as Update PCB from Schematic does
for fields: Datasheet, Description and every custom field are set from the netlist; custom fields the
symbol does not have are removed. Reference, Value and Footprint are not touched (DRC parity checks those).

  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" sync_fp_fields.py BOARD.kicad_pcb NETLIST.xml [--apply]

NETLIST.xml: kicad-cli sch export netlist --format kicadxml. Without --apply it only lists the changes.
Zone fills and teardrops are saved as loaded; nothing is refilled.
"""
import sys
import xml.etree.ElementTree as ET

import pcbnew

board_path, net_path = sys.argv[1:3]
apply = "--apply" in sys.argv
BUILTIN = {"Reference", "Value", "Footprint"}

want = {}
for c in ET.parse(net_path).getroot().iter("comp"):
    f = {"Datasheet": c.findtext("datasheet") or "", "Description": c.findtext("description") or ""}
    for fl in c.iter("field"):
        f[fl.get("name")] = fl.text or ""
    want[c.get("ref")] = f

board = pcbnew.LoadBoard(board_path)
changes = 0
removals = []  # applied after the loop: GetFields() fails on a footprint once a field was removed
for fp in board.GetFootprints():
    ref = fp.GetReference()
    if ref not in want:
        continue
    have = {fl.GetName(): fl.GetText() for fl in fp.GetFields() if fl.GetName() not in BUILTIN}
    for name, text in sorted(want[ref].items()):
        if name in BUILTIN or have.get(name) == text:
            continue
        print(f"{ref:5s} {name}: {have.get(name)!r} -> {text!r}")
        changes += 1
        if apply:
            fp.SetField(name, text)
    for name in sorted(set(have) - set(want[ref]) - {"Datasheet", "Description"}):
        print(f"{ref:5s} {name}: {have[name]!r} -> (removed)")
        changes += 1
        removals.append((fp, name))
print(f"{changes} field change(s)")
if apply and changes:
    for fp, name in removals:
        fp.Remove(fp.GetField(name))  # fields are child items of the footprint
    pcbnew.SaveBoard(board_path, board)
    print("saved", board_path)
