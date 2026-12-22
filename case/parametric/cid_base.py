"""
CID case — BASE half (cid_base.step).  Bottom clamshell: laser bay + window pocket, M8 port,
battery + board retention, bottom-up screw bores, lanyard tunnel.

CHANGELOG (base-relevant; layout-level history in cid_params.py):
  REV O  — M8 port rebuilt for the real Amphenol 8-04PMMS-SF7001 (Ø8.2 D-bore, 7.1 flat, <=1.9
           sealing panel, flat O-ring land; nut clamps inside). Smooth/epoxy the land + bore.
  REV S  — laser window -> pressure-mount aperture (flat inner land, no rabbet/bond); two
           front-wall corner GUSSETS take the insert's M2 wing screws.
  REV S3 — gussets grounded to the floor (floated 1.5); front standoffs -> full-height towers
           (were 1.5-thick cantilevers floating 10.5 up).
  REV S3e/f — battery moved rear (cell Y57.5-107.5); front standoffs -> plain full-height posts;
           battery cross-ribs WELD THROUGH the posts (per tmiller "they should connect");
           4 wall-fed X-stop rails locate the cell in the wider cavity.
  REV S4c— lanyard = Ø6 DIAGONAL CORNER TUNNEL through the rear-left rail (decoded from tmiller's
           SOLID.stp), below the parting; interior triangular filler keeps >=1.2 wall.
  REV S5 — clamshell screws bottom-up: flush counterbores in the bottom face (base has
           through-bores, no inserts); dowels -> base-side POCKETS (pins print in the top).
  REV S8 — BOARD_Z 12.0 -> 12.7 = the PCB's real underside (standoffs now SEAT the PCB; the old
           0.7 gap bowed the board on tightening).
  REV S9 — laser aperture recentred Z8 -> 7.5 + widened 22 -> 25 (the RX Ø10 was clipped).
  REV S11— laser bay side walls + rear lintel + roof strip DELETED (per tmiller: redundant
           surround; the insert + clip posts retain the module). Clip boss pads KEPT.
  REV S12— gasket locating pips + S7b floor recess DELETED; laser hood DELETED (flat front face
           is the drop guard); pane POCKET added: full-height side rails.
  REV S13— pocket completed per tmiller: TOP RETAINER bar (stepped underside fences gasket at
           Z15.2 + pane at Z16.2), corner FILLS to the side walls, everything to the parting lip
           Z19 = solid seal land across the front. REAR TAIL PAD under the module end (top Z1.95,
           0.05 bump-stop; the tail underside is Z2.0 — higher than the head's Z0.96).
  REV S13b— insert/pocket assembly clearance 0.1 (the S12 rail faces overlapped the insert 0.15).
  REV S13c— standoff shave cleanup (per tmiller "still not clean"): ONE flush shave per front
           post AT the rib plane Y57.5 (the old py+2.4 D-flats + Y107.7 rear shave pre-dated the
           rib adds, which painted material back over them = stepped notches at all 4 posts).
  REV T  — M8 Amphenol port -> M11 USB-C. Barrel drops to Z6.5: the barrel passes UNDER the board and
           the REAL board underside is Z12.70 (measured at the fit transform — the stale union comment
           said 15.5), so at Z8 the Ø11 barrel hit the board (~0.9 into it); at Z6.5 it clears by 0.7.
           Ø11.30 D-keyed hole + Ø14.3 flange pocket + external 20-410 bottle boss (screw-on cap / tail-spike) +
           a local floor recess for the printed non-ferrous M11 nut (Ø15 nut dips below Z0).

VERIFY NOTE: base-vs-battery reads ~4-8 mm^3 in fit checks — a micron-thin sheet over the whole
cell footprint (the battery STEP's bottom face sits ~5 um below Z0). Boolean artifact of a
designed floor contact, not an interference.

PRINT: parting-face-up (flat bottom face on the bed). Supports: none required in the laser bay
(the pocket's retainer undersides are narrow rail-to-rail bridges, 0.7 + 1.55 wide — stock
bridging, NO supports in the pocket); slicer supports OK in the open battery pocket if offered.
"""
from cid_params import *

base = make_shell() & box(OX0-5, OY0-5, OZ0-5, OX1+5, OY1+5, PART_Z)

# --- lanyard: diagonal corner tunnel (REV S4c; interior REINFORCED 2026-07-14) ----------------
# tmiller: "reinforcing the inside makes it thicker + useful" — keep the loop where it is and thicken
# the WALL, don't move the tunnel. Add a solid CORNER BLOCK behind the board (board rear = Y115; the
# block Z0..10 is below the board's Z12.70 underside anyway) that pushes the cavity void >=3 mm off the
# bore at the rear-left corner. Outer side is the cord exit; no live cavity space lost.
base = base + box(WX0, 115.5, IZ0, 9.5, IY1, 10.0)
_tun = Pos(*LAN_AX_PT) * Rotation(0, 0, 45) * Rotation(0, 90, 0) * Cylinder(LAN_TUN_R, 44, align=(C, C, C))
base = base - _tun
def _oval_edges(shape):
    out = []
    for e in shape.edges():
        c = e.bounding_box().center()
        if c.Z < 0.5 or c.Z > 7.5: continue
        if (c.X < OX0 + 0.6 and OY1 - 19.0 < c.Y < OY1 - 6.0) or (c.Y > OY1 - 0.6 and OX0 + 2.0 < c.X < OX0 + 13.5):   # the two exit ovals, keyed to the rear-left corner
            out.append(e)
    return out
try:    base = fillet(_oval_edges(base), radius=0.8)          # smooth the exit ovals
except Exception:
    try:    base = chamfer(_oval_edges(base), length=0.5)
    except Exception as _e: print("WARN: tunnel oval smoothing failed:", _e)

# --- laser window (front -Y): OPTICAL APERTURE through the thick front land + a RECESS the insert
# nests into. REV S15 (tmiller "make the wall thicker without moving the laser by inserting it into a
# deeper cavity"): the front wall is now WALL_FRONT (6.5) thick — the cavity face IY0=3.0 moved
# inward, the outer face is pinned. The window = a 25x12 aperture through the front LAND (still 3 mm
# to the outer face, so optical depth is unchanged) + a rectangular RECESS bored from the cavity face
# back to the seal plane LAS_LAND_Y. T3: the pane BONDS to that land (no gasket); pane->insert drops into the recess and the wall
# wraps it on all four sides (X-locates + caps it at Z15.9) and reaches the parting lip Z19 SOLID
# full-depth. Stack Y-positions key off LAS_LAND_Y (not IY0), so the module does NOT move. This one
# recess replaces the S12/S13 side-rail + stepped-top-retainer + corner-fill patchwork.
_ar = LAS_WIN_CORNER                                                          # rounded aperture corners (R2, like the screen window)
base = base - extrude(Pos(LAS_CX, OY0-0.2, LAS_CZ) * Rotation(-90, 0, 0) * RectangleRounded(LAS_W, LAS_H, _ar),
                      amount=(LAS_LAND_Y+0.05)-(OY0-0.2))                     # optical aperture through the front land (25x12, R2 corners)
_lc = LAS_WIN_CHAMFER                                                         # 45deg mud-shed flare on the OUTER mouth (like the screen face chamfer)
base = base - loft([Pos(LAS_CX, OY0+_lc, LAS_CZ) * Rotation(90, 0, 0) * RectangleRounded(LAS_W, LAS_H, _ar),
                    Pos(LAS_CX, OY0-0.1, LAS_CZ) * Rotation(90, 0, 0) * RectangleRounded(LAS_W+2*_lc, LAS_H+2*_lc, _ar+_lc)])
base = base - box(5.75, LAS_LAND_Y, IZ0, 37.25, IY0+0.15, 15.9)             # insert+pane RECESS (0.1 X-clear to the 31.3-wide insert; wall caps it at Z15.9; pane BONDS to the recess-front land at LAS_LAND_Y)
# REV T3 (fork C): the front-wall corner GUSSETS + their two M2 wing-screw pilots are DELETED — the
# pane BONDS to the recess-front land (above), so there is no -Y clamp and the corners come free for
# the smooth-uniform shell.

# --- LASER MOUNT printed into the base (rev U: no insert, no silicone) -------------------------------
# The head block (26 x 13, the module's first ~7 mm) sits face-on the pane. RX side: a rigid X-DATUM WALL
# at LAS_XDATUM with a lip over the head's top-right edge (0.1 clear: retention only). Floor: a Z-DATUM
# CRADLE. TX side: a floor-rooted spring BLADE; its NUB pushes the head onto the X datum and its HOOK over
# the top-left edge pushes it right AND down onto the cradle, LAS_PRELOAD deep when free. Every downward
# face is >= 50deg, so it all prints unsupported. Assembly: tip the right edge under the lip, press the
# left side down past the hook.
_lb = laser_module().bounding_box()
LX0, LX1, LZT = _lb.min.X, _lb.max.X, _lb.max.Z                     # head 8.45..34.45, top Z14
_hy1 = LAS_MNT_Y0                                                   # head block's rear end, read off the STEP
while True:
    _s = [f.bounding_box() for s in laser_module().solids() for f in section(s, Plane.XZ.offset(-(_hy1 + 0.1))).faces()]
    if not _s or min(b.min.X for b in _s) > LX0 + 0.1:
        break
    _hy1 += 0.1
assert _hy1 - LAS_MNT_Y0 >= 2.5, "laser head gives only %.1f mm of mount zone behind the pane slot" % (_hy1 - LAS_MNT_Y0)
_hz0, _hz1 = LAS_MNT_Y0, _hy1 - 0.2                                 # contact features stay on the head block
# RX X-datum wall + lip (lip underside rises 50deg away from the wall, 0.1 clear over the head's top edge)
base = base + box(LAS_XDATUM, LAS_MNT_Y0, IZ0, LAS_XDATUM + 2.0, LAS_MNT_Y1, LZT + 0.1)
_lip = Polyline((LAS_XDATUM + 2.0, LZT + 0.1), (LAS_XDATUM + 0.05, LZT + 0.1), (LX1 - 0.8, LZT + 0.1 + 0.85 * 1.2),
                (LX1 - 0.8, LZT + 1.4), (LAS_XDATUM + 2.0, LZT + 1.4), close=True)
base = base + Plane.XZ.offset(-_hz0) * extrude(make_face(_lip), amount=-(_hz1 - _hz0))
# Z-datum cradle under the head
base = base + box(LX0 + 0.5, _hz0, IZ0, LX1 - 0.5, _hz1, LAS_ZDATUM)
# TX spring blade: floor-rooted, flexes in X at the top
_xb = LX0 - 0.9                                                     # blade inner face (0.9 off the head side)
base = base + box(_xb - LAS_SPRING_T, LAS_MNT_Y0, IZ0, _xb, LAS_MNT_Y1, LZT - 1.6)
# NUB (X preload): 57deg underside, flat contact face LAS_PRELOAD into the head's left side, free top
_nub = Polyline((_xb, LZT - 7.0), (LX0 + LAS_PRELOAD, LZT - 5.0), (LX0 + LAS_PRELOAD, LZT - 3.5), (_xb, LZT - 2.5), close=True)
base = base + Plane.XZ.offset(-(_hz0 + 0.3)) * extrude(make_face(_nub), amount=-(_hz1 - _hz0 - 0.6))
# HOOK over the top-left edge: 51deg catch face (reaches LAS_PRELOAD past the edge when free), 45deg lead-in on top
_cz = LZT - 1.6
_hook = Polyline((_xb - LAS_SPRING_T, _cz), (_xb, _cz), (LX0 + 0.8, _cz + 2.1), (LX0 + 0.8, LZT + 0.8),
                 (_xb, LZT + 2.5), (_xb - LAS_SPRING_T, LZT + 2.5), close=True)
base = base + Plane.XZ.offset(-_hz0) * extrude(make_face(_hook), amount=-(_hz1 - _hz0))

# --- rear charge contacts (+Y face) ------------------------------------------------------------
# Four brass M2.5 x M25_L screws (cid_params CHG_*) are driven from inside, each through a solder lug (LUG,
# tab bent over the head, wire soldered through its tab hole beforehand): through the boss and the rear wall, so
# each screw's end sits flush in the rear face and is the pad. Thread sealant on each screw seals it. The boss
# face sits a lug thickness behind the heads.
_lr = LUG.A / 2 + CHG_BOSS_GAP
_xs, _zs = [p[0] for p in CHG_PTS], [p[1] for p in CHG_PTS]
base = base + box(min(_xs) - _lr, CHG_BOSS_Y, IZ0 - 0.01, max(_xs) + _lr, IY1 + 0.01, max(_zs) + _lr)
for _x, _z in CHG_PTS:
    _pilot = Pos(_x, CHG_BOSS_Y, _z) * (Rotation(-90, 0, 0) * m25_pilot(0, 0, 0, OY1 - CHG_BOSS_Y + 0.2))   # mouth on the boss, out through the rear face
    assert _pilot.distance_to(_tun) >= 3.0, "contact screw X%.0f Z%.0f is %.2f mm from the lanyard bore (keep >= 3)" % (_x, _z, _pilot.distance_to(_tun))
    base = base - _pilot

# REV T4c (2026-07-15): the front screen-retainer SHELF is RETIRED. The screen scooted back +6, so the
# retainer's 2 FRONT corners now get real LID screws (SCR_POST @ Y7.2) instead of resting on a base shelf —
# the retainer is fully lid-referenced + captured at all 4 corners. (Was: base + box(13,IY0-0.6,18,29,6,PART_Z).)


# --- parting-seal RIB: a continuous bead on the base parting land 0.75 outboard of the cavity edge,
# looping INBOARD of every screw round its boss, proud PRIB_H into the flat 1 mm gasket. Halves are
# modelled coincident, so verify reads the proud rib as an intended top-vs-base contact (the gasket bite).
base = base + extrude(Pos(0, 0, PART_Z) * parting_rib_2d(), amount=PRIB_H)

# --- board standoffs (board lives in the BASE since REV R; mags ride with the laser) ----------
BOARD_Z = 13.2    # REV T3f: raised 0.5 (was 12.7) for USB-C barrel clearance (1.88 headroom to top shell verified). standoffs SEAT the PCB
BOARD_REAR  = [(7.2, 110.9), (34.8, 110.5)]   # behind the battery -> full-height posts from the floor
BOARD_FRONT = [(7.2, 54.9),  (34.4, 54.7)]    # ahead of the cell -> full-height posts (REV S3e)
for (px, py) in BOARD_REAR:
    base = base + (Pos(px, py, IZ0) * Cylinder(3.25, BOARD_Z-IZ0, align=(C, C, MN)))
for (px, py) in BOARD_FRONT:
    base = base + (Pos(px, py, IZ0) * Cylinder(3.25, BOARD_Z-IZ0, align=(C, C, MN)))     # full-height post
    base = base - box(px-3.3, 57.5, IZ0, px+3.3, py+3.35, BOARD_Z+0.1)                   # S13c shave flush at the rib face Y57.5. S13e (tmiller, called out 2x): start at IZ0, NOT IZ0-0.1 -> the shave no longer gouges 0.1 mm into the cavity floor behind the post
for (px, py) in BOARD_REAR + BOARD_FRONT:
    base = base - m25_pilot(px, py, BOARD_Z, 7.5, down=True)                                # M2.5x8 through the board

# --- battery retention (cell X3.9-37.9 Y57.5-107.5 Z0-10; foam pad Z10-12 under the board) -----
# cross-ribs BUTT the cell ends and WELD THROUGH the posts (per tmiller); X14-28 gaps = cell leads.
base = base + box(WX0, 56.5, IZ0, 14.0, 57.5, 11.5) + box(28.0, 56.5, IZ0, WX1, 57.5, 11.5)
base = base + box(WX0, 107.5, IZ0, 14.0, 108.5, 11.5) + box(28.0, 107.5, IZ0, WX1, 108.5, 11.5)
# X-stops: wall-fed rails at 0.2 cell clearance, Y-extended to WELD into the cross-ribs.
for (y0, y1) in ((56.5, 60.7), (104.1, 108.5)):
    base = base + box(WX0, y0, IZ0, 3.7, y1, 11.0)
    base = base + box(38.1, y0, IZ0, WX1, y1, 11.0)

# --- laser bay (S11: open bay — the insert + clip posts do the retaining) ----------------------
# REAR SUPPORT PADS (S13e — tmiller's edit, height corrected). Two pads flank the module tail under
# the clip band (Y41-46), replacing S13's token centre pad. They bear the module's UNDERSIDE RAILS:
# the M88B tail is hollow-high (Z3.5-10.5) between rails; the rails bottom at Z1.50 (X9-11 left,
# X32-34 right), so a flat pad tops at 1.45 (0.05 bump-stop). Clip presses the tail DOWN, these bear
# it UP = a real clamp at one station. (tmiller drew these to Z8.32 without the module in-file; the
# rails cap a flat pad at 1.45. Footprint is his; stepped pads could add fill under the hollow zones.)
base = base + box(8.0,  CLBY0, IZ0, 16.4, CLBY1, 1.45)     # left  rear support pad (moves with the module)
base = base + box(26.4, CLBY0, IZ0, 34.8, CLBY1, 1.45)     # right rear support pad
# clip BOSS PADS (the separate cid_laser_clip screws down onto these; module tail seats at Z11.5)
base = base + box(WX0, CLBY0, IZ0, CLPAD_X0, CLBY1, SEAT_Z)            # left boss pad
base = base + box(CLPAD_X1, CLBY0, IZ0, WX1, CLBY1, SEAT_Z)            # right boss pad
for bx in (BXL, BXR):
    base = base - m25_pilot(bx, (CLBY0+CLBY1)/2, SEAT_Z, 7.0, down=True)       # M2.5x8 through the 2 mm clip: tip 5.5, pilot to 4.5

# --- clamshell screws (bottom-up): recessed CB + O3.4 through-bore up the boss; cut LAST so no later feature plugs a bore
for sx in SCREW_X:
    for sy in SCREW_Y:
        base = base - (Pos(sx, sy, OZ0-0.1) * Cylinder(CB_D/2, CB_DEPTH+0.1, align=(C, C, MN)))
        base = base - (Pos(sx, sy, OZ0+CB_DEPTH-0.1) * Cylinder(CLEAR_D/2, (PART_Z-OZ0)-CB_DEPTH+0.3, align=(C, C, MN)))

# --- FDM gate waivers (adopted 2026-08-03, first time this part was gated) --------------------
# THE BASE IS PRINTED WITH SLICER-GENERATED SUPPORTS and they remove easily (tmiller,
# 2026-08-03). So "unsupported" here does not mean "will fail" — it means "the slicer must put
# support under it". The gate stays ON so a NEW overhang somewhere support might not reach still
# fails the build; these 14 are the known, accepted ones.
_CB_Z = OZ0 + CB_DEPTH          # the counterbore shoulder plane
_BASE_WAIVERS = [((sx, sy, _CB_Z), 3.0,
                  "M3 clamshell counterbore shoulder: enclosed annular bridge around the CLEAR_D "
                  "bore, anchored all round — self-supporting, no support needed")
                 for sx in SCREW_X for sy in SCREW_Y]
_BASE_WAIVERS += [
    ((21.5, -0.5, 15.0), 6.0,
     "FRONT laser end: the pane RECESS roof, capped at Z15.9 by the S15 rebuild, plus the "
     "two aperture ledges below it (3.15 / 1.83 / 1.27 mm wide, ~13 mm of air beneath). NOTE the "
     "module docstring still claims 'no supports in the laser bay' from the S12/S13 rail design "
     "that S15 replaced — the roof is now a 31.5 mm span, not a 0.7/1.55 mm rail bridge. "
     "Printed on slicer support, removes easily (tmiller 2026-08-03)"),
]
_BASE_WAIVERS += [((x, 1.3, 15.9), 3.0, "FRONT laser end: the same pane-recess roof, sampled elsewhere along its 31.5 width "
                   "(printed on slicer support, tmiller 2026-08-03)") for x in (8.0, 13.0, 18.0, 23.0, 28.0, 33.0)]

finish("cid_base", base, print_up=(0, 0, 1), fdm_waivers=_BASE_WAIVERS)   # parting-face UP
