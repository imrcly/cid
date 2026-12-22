"""Which field changes make FootprintNeedsUpdate report a difference? Starts from two fresh library copies and
changes one property at a time on one of them. KiCad pcbnew API.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" needs_update_fields.py LIBRARY_DIR.pretty NAME
"""
import sys

import pcbnew

lib_dir, name = sys.argv[1:3]
lib = pcbnew.FootprintLoad(lib_dir, name)


def fresh():
    return pcbnew.FootprintLoad(lib_dir, name)


tests = {
    "unchanged": lambda t: None,
    "reference text": lambda t: t.SetReference("FID1"),
    "value text": lambda t: t.SetValue("Fiducial"),
    "reference hidden": lambda t: t.Reference().SetVisible(False),
    "extra empty field": lambda t: t.Add(pcbnew.PCB_FIELD(t, t.GetNextFieldOrdinal(), "PARTREV")),
    "KiLib field hidden->shown": lambda t: t.GetField("KiLib_Generator").SetVisible(True),
    "KiLib field removed": lambda t: t.Remove(t.GetField("KiLib_Generator")),
    "reference moved": lambda t: t.Reference().SetFPRelativePosition(pcbnew.VECTOR2I(0, pcbnew.FromMM(-2.5))),
}
for label, change in tests.items():
    t = fresh()
    change(t)
    print(f"{label:28} needs update: {t.FootprintNeedsUpdate(lib)}")
