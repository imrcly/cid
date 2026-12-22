"""Save a copy of a footprint under a new name in the same .pretty library, through KiCad's API.

  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" rename_footprint.py LIB.pretty OLD NEW [DESCRIPTION]
The old file is left in place; remove it once nothing references it.
"""
import sys

import pcbnew

lib, old, new = sys.argv[1:4]
fp = pcbnew.FootprintLoad(lib, old)
assert fp is not None, f"{old} not found in {lib}"
fp.SetFPID(pcbnew.LIB_ID("", new))
if len(sys.argv) > 4:
    fp.SetLibDescription(sys.argv[4])
pcbnew.FootprintSave(lib, fp)
print(f"saved {lib}/{new}.kicad_mod")
