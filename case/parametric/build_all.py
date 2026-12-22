"""Regenerate every CID case part (one file per part; comment a line out to freeze that part —
e.g. when a newer version of it is maintained in a different CAD system)."""
import importlib

for mod in (
    "cid_base",
    "cid_top",
    "cid_laser_clip",
    "cid_bracket",           # one-piece screen + keypad bracket
    "cid_charger",           # charging clip: sleeve over the rear end, spring strip onto the rear contacts
    "cid_gasket_mould",      # tooling: open tray the parting gasket is cast in (follows gasket_2d)
):
    importlib.import_module(mod)
print("build_all: done")
