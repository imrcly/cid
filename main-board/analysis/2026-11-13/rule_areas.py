"""List rule areas (keepouts) on a board with name, layers, bbox and what they forbid (KiCad pcbnew API).

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" rule_areas.py board.kicad_pcb
"""
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
areas = [(None, z) for z in b.Zones() if z.GetIsRuleArea()]
for fp in b.GetFootprints():
    areas += [(fp.GetReference(), z) for z in fp.Zones() if z.GetIsRuleArea()]
for owner, z in areas:
    bb = z.GetBoundingBox()
    forbid = [k for k, f in (("tracks", z.GetDoNotAllowTracks), ("vias", z.GetDoNotAllowVias),
                             ("pads", z.GetDoNotAllowPads), ("pour", z.GetDoNotAllowZoneFills),
                             ("footprints", z.GetDoNotAllowFootprints)) if f()]
    print(f"{owner or 'board'} '{z.GetZoneName()}' layers {z.GetLayerSet().CuStack().size()} cu "
          f"x {pcbnew.ToMM(bb.GetLeft()):.2f}..{pcbnew.ToMM(bb.GetRight()):.2f} "
          f"y {pcbnew.ToMM(bb.GetTop()):.2f}..{pcbnew.ToMM(bb.GetBottom()):.2f} forbids {','.join(forbid)}")
