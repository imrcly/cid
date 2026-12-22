"""Remaining 2026-11-13 board fixes, through KiCad's pcbnew API:
- FID1-3: add the library's hidden KiLib_Generator field (the only difference from KiCad 10.0.7's copy)
- a board name/revision label on the bottom silkscreen
- the carrier_r9 PCBWay rule floor (vault: KiCad PCBWay board base), keeping min_resolved_spokes at 1
- Default net class via 0.45 / 0.25 mm, matching every placed via
- refill zones, save

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" board_finish.py board.kicad_pcb "LABEL" X Y [--apply]
"""
import sys

import pcbnew

board_path, label, x, y = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
apply = "--apply" in sys.argv
mm, MM = pcbnew.ToMM, pcbnew.FromMM
b = pcbnew.LoadBoard(board_path)

for ref in ("FID1", "FID2", "FID3"):
    fp = b.FindFootprintByReference(ref)
    if fp.GetField("KiLib_Generator") is None:
        print(f"{ref}: add KiLib_Generator='fiducial'")
        if apply:
            f = pcbnew.PCB_FIELD(fp, fp.GetNextFieldOrdinal(), "KiLib_Generator")
            f.SetText("fiducial")
            f.SetVisible(False)
            f.SetLayer(pcbnew.F_SilkS)
            f.SetPosition(fp.GetPosition())
            fp.Add(f)

print(f"label {label!r} on B.Silkscreen at ({x}, {y}), 0.8 mm, mirrored")
if apply:
    t = pcbnew.PCB_TEXT(b)
    t.SetText(label)
    t.SetLayer(pcbnew.B_SilkS)
    t.SetMirrored(True)
    t.SetTextSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
    t.SetTextThickness(MM(0.15))
    t.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    b.Add(t)
    bb = t.GetBoundingBox()
    print(f"  label box x {mm(bb.GetLeft()):.2f}..{mm(bb.GetRight()):.2f}  y {mm(bb.GetTop()):.2f}..{mm(bb.GetBottom()):.2f}")

bds = b.GetDesignSettings()
floor = {  # carrier_r9.kicad_pro board.design_settings.rules; min_resolved_spokes left at the board's 1
    "m_TrackMinWidth": 0.127, "m_ViasMinSize": 0.303, "m_ViasMinAnnularWidth": 0.0762,
    "m_MinThroughDrill": 0.2, "m_HoleClearance": 0.1778, "m_HoleToHoleMin": 0.2794,
    "m_CopperEdgeClearance": 0.35, "m_MinClearance": 0.0508,
}
for attr, val in floor.items():
    print(f"{attr}: {mm(getattr(bds, attr)):.4f} -> {val}")
    if apply:
        setattr(bds, attr, MM(val))
nc = bds.m_NetSettings.GetDefaultNetclass()
print(f"Default via: {mm(nc.GetViaDiameter()):.3f}/{mm(nc.GetViaDrill()):.3f} -> 0.45/0.25")
if apply:
    nc.SetViaDiameter(MM(0.45))
    nc.SetViaDrill(MM(0.25))
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(board_path, b)
    print("refilled and saved")
