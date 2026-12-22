"""Give FID1-FID3's pads the global-fiducial fabrication property their library footprint has (KiCad
Fiducial_1mm_Mask2mm), so KiCad stops reporting a library mismatch and the Gerber X2 attributes mark them.

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" fid_property.py board.kicad_pcb
"""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
lib = pcbnew.FootprintLoad("C:/Program Files/KiCad/10.0/share/kicad/footprints/Fiducial.pretty", "Fiducial_1mm_Mask2mm")
for ref in ("FID1", "FID2", "FID3"):
    fp = b.FindFootprintByReference(ref)
    for pad in fp.Pads():
        pad.SetProperty(pcbnew.PAD_PROP_FIDUCIAL_GLBL)
    print(f"{ref}: pad property {fp.Pads()[0].GetProperty()}, needs update: {fp.FootprintNeedsUpdate(lib)}")
pcbnew.SaveBoard(sys.argv[1], b)
