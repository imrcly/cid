"""Find which difference makes KiCad flag a board footprint as not matching its library copy: start from the
library footprint and apply the board copy's properties one at a time, asking FootprintNeedsUpdate after each.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" needs_update.py board.kicad_pcb REF LIBRARY_DIR.pretty
"""
import sys

import pcbnew

board_path, ref, lib_dir = sys.argv[1:4]
b = pcbnew.LoadBoard(board_path)
fp = b.FindFootprintByReference(ref)
name = fp.GetFPID().GetLibItemName().wx_str()
lib = pcbnew.FootprintLoad(lib_dir, name)
print("board vs lib, needs update:", fp.FootprintNeedsUpdate(lib))

trial = pcbnew.FootprintLoad(lib_dir, name)
steps = [
    ("reference text", lambda t: t.SetReference(fp.GetReference())),
    ("value text", lambda t: t.SetValue(fp.GetValue())),
    ("reference hidden", lambda t: t.Reference().SetVisible(fp.Reference().IsVisible())),
    ("value visibility", lambda t: t.Value().SetVisible(fp.Value().IsVisible())),
    ("attributes", lambda t: t.SetAttributes(fp.GetAttributes())),
]
for label, step in steps:
    step(trial)
    print(f"after {label}: board vs trial needs update: {fp.FootprintNeedsUpdate(trial)}")
for fld in fp.GetFields():
    if trial.GetField(fld.GetName()) is None:
        f = pcbnew.PCB_FIELD(trial, trial.GetNextFieldOrdinal(), fld.GetName())
        f.SetText(fld.GetText())
        f.SetVisible(fld.IsVisible())
        f.SetLayer(fld.GetLayer())
        trial.Add(f)
        print(f"after adding field {fld.GetName()}: {fp.FootprintNeedsUpdate(trial)}")
