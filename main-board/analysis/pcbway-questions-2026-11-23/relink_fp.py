"""Point board footprints at another library footprint name, keeping their pads, graphics and fields;
the description is taken from the library footprint.

  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" relink_fp.py BOARD.kicad_pcb LIB.pretty LIB:NAME REF...
Use only when the new library footprint is the same land pattern under a new name.
"""
import sys

import pcbnew

board_path, lib_dir, link, *refs = sys.argv[1:]
lib, name = link.split(":", 1)
src = pcbnew.FootprintLoad(lib_dir, name)
assert src is not None, f"{name} not found in {lib_dir}"
board = pcbnew.LoadBoard(board_path)
for ref in refs:
    fp = board.FindFootprintByReference(ref)
    assert fp is not None, ref
    old = fp.GetFPIDAsString()
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    fp.SetLibDescription(src.GetLibDescription())
    print(f"{ref}: {old} -> {fp.GetFPIDAsString()}")
pcbnew.SaveBoard(board_path, board)
