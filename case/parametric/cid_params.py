"""
CID case — SHARED PARAMETERS + helpers for the per-part build scripts.  REV S13c.

The case was one monolithic script (cid_case_b123d.py) through REV S13; it is now SPLIT one file
per printed part (per tmiller 2026-07-02: if a part is superseded by a version made in another CAD
system, the old script must not silently regenerate it). Regenerate individual parts:

    python cid_base.py            (or cid_top.py, cid_bracket.py, cid_laser_clip.py)
    python build_all.py           (everything)

Run with a python that has build123d (the b123d venv or system python).
Outputs land in case/parametric/out/ as <part>.step + <part>.stl.

Coordinate frame = the global mm frame the component STEPs are laid out in, so the real component
models (now in case/hardware/) drop in unchanged for fit-checking (transforms in case/README.md).
Fit verification: python verify_fits.py (all pair intersections + closure, build123d-based).

Why build123d: the legacy FreeCAD case (cid_case.FCStd, removed) was a baked B-rep that OCC could
not reliably fillet; code-first rebuilds make fillets parametric and robust.

LAYOUT CHANGELOG (global decisions; part-specific history lives in each part file):
  REV R  — board -> BASE (both MMC5983MA mags ride with the laser in one rigid half; parting
           Z15.5 -> 19); battery to the floor + foam pad; keypad -> internal retainer; parting
           seal -> flat die-cut gasket; OLED glass up under the pane.
  REV S  — both windows -> INSIDE PRESSURE-MOUNT cartridges (wall -> gasket -> pane -> printed
           insert; no adhesive, field-serviceable); cavity 40 -> 43, external 58 -> 61 (tmiller:
           "repairable is worth a little bit wider"). 6 printed parts total.
  REV S5 — clamshell screws BOTTOM-UP (heads flush in the base's bottom face; top exterior
           featureless); registration dowels -> pins PRINTED into the top half.
  REV S6b— every M2 position deepened -> ONE screw SKU everywhere (16x M2x8, self-tap pilots).
  REV S10— clamshell screws + dowels RAIL-CENTRED (X -5.0/47.0) and the top's heat-set pockets
           deepened to 7.2 (1.5 relief well; McMaster 94459A140, OD 4.72 -> 2.14 mm walls).
  REV S12— both windows' proud guard rims/hoods DELETED (panes sit 3.25/3.75 behind FLAT faces —
           the faces are the drop guards); laser gasket pips -> pane POCKET registration.
  REV S15— tmiller review pass (6 fixes):
           (1) KEYPAD RETAINER ring OUTER 39.4 -> 42.0 so it backs the top's sealing rib (was
               stopping at the rib centreline -> flange never sealed under it) + stiffer.
           (2) SCREEN mount REBUILT on the REAL OLED (1_5inch_oled_module, not the wrong oled-1.5in-b):
               O3.0 holes @ 39.5x32.0, PCB 44.5x37.0, glass 33.9 wide; rigid perimeter-frame carrier,
               O2.9 register-stub bosses locate it, M2 single-SKU clamp, pane pressed on the 2 margins.
           (3) LASER INSERT cap+cradle -> full-width stiffening BEAMS (1.2 plate couldn't load the
               pane evenly; now the 2 wing screws' force spreads wing->plate->wing).
           (4) CLAMSHELL screw heads RECESSED 2 -> 5 (CB_DEPTH) -> screw shortens M3x25 -> ~M3x20.
           (5) WALLS thickened INWARD, outer envelope pinned: FRONT 3 -> 6.5 (laser insert now nests
               in a pocket bored into it; the laser does NOT move — LAS_LAND_Y decouples the stack
               from IY0); REAR 3 -> 5.0.
           (6) PARTING RIB — a bead on the base parting land inboard of the screws (PRIB_*), tighter seal.
  REV T  — PRE-PROD respin (CASE lane): (1) FRONT display 1.5" OLED -> 1.69" ST7789V2 LCD module. The
           1.69 is BACK-MOUNT (its glass overhangs all 4 M2 holes — verified against the real STEP), so
           it can't bolt UP to ceiling standoffs like the OLED; a NEW printed cid_screen_retainer presses
           its PCB back onto the bonded window+cushion, screwed to 4 ceiling posts (still lid-referenced).
           (2) REAR M8 -> M11 USB-C: barrel drops to Z6.5 (real board underside is Z12.70, not 15.5 — at
           Z8 the barrel hit the board); printed NON-FERROUS M11 nut + external M16x1.5 boss + screw-on
           sealing CAP + removable TAIL SPIKE (cid_m11_nut / cid_port_cap / cid_tail_spike, all
           non-magnetic — hard-iron-cal rule). (3) No global wall pare was needed for fit (the 1.69 is
           narrower than the OLED and the M11 fits with a local floor recess) — walls left at S15.
  REV T2 — OUTER SHRINK (tmiller 2026-07-12 "shrink now"; interior LOCKED, envelope may only shrink):
           the side rails NECK between the screw/dowel stations — the full 9.0 rail is only needed AT
           the Ø4.72 heat-set bosses (2.14 mm walls both sides); between stations the outer face pulls
           in to NECK_WALL=3.0 from the cavity (face X -3.5/45.5), so the waist drops 61 -> 49 while
           the envelope max stays 61x131x32.5 at the 7 boss islands per side (+ grip flutes for the
           hand — BENCH B6). FRONT/REAR/FLOOR outer faces are NOT pared — each is already at its
           functional floor: FRONT face -3.5 vs -3.3 min (the 3.0 optical window land + 1.0 mud
           chamfer + the bonded-pane land behind it — a deliberate S15 keep; T3 dropped the gusset pilot);
           REAR 127.5 vs 127.4 min (locked M11 panel 3.0 + Ø13 flange recess 2.0, task pattern ~1.9);
           FLOOR -2.5 vs -2.4 min (M11 nut recess floor Z-1.2 + >=1.2 cover); TOP panel keypad-window
           web (rev8: no rebate) = 2.5 - 0.9 gland = 1.6 (was 2.5 - 0.4 rebate - 0.9 gland = 1.2).
  REV T3 — LASER MOUNT off the corners (tmiller fork C 2026-07-13, "smooth uniform 53"): the front laser
           pane is now BONDED to the front-wall land (screen precedent) instead of gasket-clamped by the
           insert's two M2 WING screws in the front-wall corners. Deletes the wings, both corner GUSSETS,
           both M2 screws and the laser die-cut gasket -> the insert narrows 42.6 -> 31.3, so the FRONT
           stops pinning the shell width. Boresight mount UNTOUCHED (RX X-datum 34.5, cradle Z0.95, TX
           silicone, cap Z-pad, rear clip — all base-borne, wing-independent). SHELL (Phase 2): scallops
           RETIRED, cavity 43 -> 35 (to the board), outer 61 -> 53 SMOOTH-UNIFORM (case/SMOOTH-53-PLAN.md).
           BENCH: re-dunk/pressure-test the re-sealed laser window.
  REV V  — FRONT display 1.9" -> Waveshare 2inch LCD Module (240x320 ST7789V, 58x35 PCB; tmiller 2026-11-24:
           more screen for bigger text). Its PH2.0 connector faces the front; its 4 hex standoffs come off and
           the bracket bears on the PCB with pins in its M2 holes. The keypad and everything behind it move back
           6.8 (length 132.5 -> 139.3); the side rails widen 9.0 -> 10.75 (53 -> 56.5) so the 2 front screen
           posts sit outboard of the 35-wide PCB with 3 mm of bracket plastic round their bores.

PRINT NOTES (REV T3): the shell is now a SMOOTH rectangle — flat outer faces, support-free parting-
face-up, with the top/bottom EDGE_R rims as before (no scallop mouths). The parting GASKET outline is
a plain rounded-rect again — re-cast from the regenerated cid_gasket_mould after any shell change.
PRINT NOTES (REV T): print BOTH halves parting-face-up (flat outer faces = full first-layer contact).
Base: supports only where each part file notes. cid_screen_retainer: flat, zero supports. Laser insert:
LIP-FACE DOWN (T3: wings deleted — no wing supports). Charging clip (cid_charger): back face DOWN, no supports.
Panes: SCREEN 33 x 38 x 1.0 clear cast acrylic — BONDED into the lid pocket from inside (the bond IS the
seal; no gasket); LASER 31 x 15.6 x 1.5 (AR) — BONDED to the front-wall land from inside (T3: the bond IS the seal; no gasket — same as the screen).

ponytail: one cavity sized to clear the component union, not per-part pockets.
"""
from build123d import *
import os, functools
import sys; sys.path.insert(0, os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "keypad"))); import keypad_params as kp

# ----------------------------------------------------------------------------
# PARAMETERS  (all mm; the global frame the component STEPs are laid out in)
# ----------------------------------------------------------------------------
# Component union to clear (real-part global bboxes, MEASURED at the verify_fits fit transforms —
# the earlier board Z15.5/OLED numbers were stale pre-REV-R/S16 values): board X4..38 Y51..115
# Z13.20..19.04 (PCB underside 13.20 — raised 0.5 for USB barrel clearance) | battery X3.9..37.9 Y57.5..107.5
# Z0..10 | 2.0" LCD X3.50..38.50 Y3.20..61.20 Z18.70..28.30 (glass on +Z, PH2.0 connector on the -Z
# BACK at the front end; standoffs removed) | laser X8.4..34.4 Y2..48.8 Z1..14 | rear contact strip behind the board.
WALL_END  = 3.0     # generic wall ref (front/rear now use WALL_FRONT/WALL_REAR below)
# REV S15 (tmiller "make the wall thicker without moving the laser by inserting it into a deeper
# cavity"): FRONT + REAR walls thicken INWARD (outer envelope pinned). The laser insert now nests
# into a pocket bored into the thick front wall, so the wall wraps the window and the laser stays put.
WALL_FRONT= 6.5     # front wall — thick enough to enclose the laser pane+plate recess (IY0=3.0 >= plate back 2.2, T3)
WALL_REAR = 5.0     # rear wall — thicker; the M8 sealing panel shifts inward with it (deeper flange recess)
SIDE_RAIL = 10.75   # sets the outer width from the component envelope IX0/IX1 (outer 56.5 wide, rev V: the front screen posts' tabs, 0.25 off the wall)
SIDE_WALL = 3.0     # rev U: side walls are 3.0 thick, with O8.8 bosses round the 10 clamshell screws
LID_EDGE_CH = (3.5, 4.0)   # lid ceiling-to-side-wall chamfer (in, down), full length — stiffens the lid face (tmiller)
BOSS_R    = 4.4     # clamshell screw/insert boss (insert-coupon boss O9, less 0.1 so the rev-15 keypad clears)
BOSS_FILLET = 2.0   # vertical fillet where each boss meets a wall (tmiller: smooth joint, reinforces the wall)
FLOOR     = 2.5     # bottom / top panel
PART_Z    = 19.0    # parting plane — ABOVE the board (REV R): board top Z18.5, OLED bottom Z19.5

# OUTER ENVELOPE IS FIXED (grow inward only): OY0/OY1 are anchored; the front/rear CAVITY faces
# (IY0/IY1) move inward by the added wall thickness, so external 61x131 is unchanged.
OY0, OY1  = -3.5, 135.8                     # outer front/rear faces; rev V +6.8: the keypad sits behind the 58-long 2.0" module (was 129.0)
IX0, IX1  = 3.5, 38.5                       # component envelope (board/battery/laser stops key off it); the cavity wall is WX0/WX1 (T3: shrunk to the board/battery X3.9..38 once the laser insert came off the corners — was 43 to clear the old 42.6 insert)
IY0, IY1  = OY0+WALL_FRONT, OY1-WALL_REAR   # 3.0 .. 130.8  (cavity front/rear, moved inward)
IZ0, IZ1  = 0.0, 27.5                       # cavity floor / ceiling

OX0, OX1  = IX0-SIDE_RAIL, IX1+SIDE_RAIL   # -7.25 .. 49.25 (56.5 wide, smooth-uniform)
WX0, WX1  = OX0+SIDE_WALL, OX1-SIDE_WALL   # -4.25 .. 46.25 cavity side-wall faces
OZ0, OZ1  = IZ0-FLOOR, IZ1+FLOOR           # -2.5 .. 30.0 (32.5 tall)

CORNER_R  = 4.0     # vertical corner round (hand-friendly, dry-bag-safe)
EDGE_R    = 2.0     # top & bottom perimeter round

# parting seal = FLAT CAST GASKET (cid_gasket_mould) on the flat parting land (holes for the 10 screws);
# ~25% squeeze at spec torque. The REV B-Q O-ring gland is gone (GLAND_* retired).
# REV S15 (tmiller "a thin rib around the case edge where the gasket goes ... would make the seal
# tighter"): a continuous BEAD on the base parting land ~0.75 outboard of the cavity edge, INBOARD of
# the 10 screws, biting the flat gasket for higher local squeeze (same idea as the keypad rib KRIB).
PRIB_W, PRIB_H = 1.0, 0.35              # parting rib: width, proud height (~35% bite on the 1 mm gasket)
GASKET_T = 1.0                          # parting gasket thickness — cast in cid_gasket_mould


# keypad (top) — SEALED OVERLAY (REV S17; geometry from keypad/keypad_params.py = kp, the SINGLE
# source of truth). ONE silicone skin whose OUTER face IS the sealed device surface — buttons do NOT
# pierce it. Case interface: ONE window (bumps poke through) + a FLAT outer face (the overlay laps
# PROUD onto it — rev8, was a rebate) + ONE perimeter GLAND on the panel INNER face taking the bead.
# RETIRED with the old through-panel/double-seal design: KEY_BUTTONS, KEY_HOLE_CLR, KEY_NECK_DRAFT,
# KEY_CS_D, KSEAL_W/L/R, KBG_W/D, KRIB_W/H (the last two, KSEAL_W/KBG_W, went in the REV S17 retainer pass).
KEY_CX, KEY_CY = kp.KEY_CX, kp.KEY_CY   # keypad field centre (case frame) — sourced from kp
# rev6 CONTACT-PCB RE-SYNC (2026-07-13): the keypad refactor (cf492ab) necked the contact PCB 34->28
# and the overlay flange 40->30; these were stale 34/40 literals that the retainer + verify/render
# proxies keyed off. Now SOURCED from kp so the case footprints can't drift from the keypad again.
KEY_AP_W, KEY_AP_L = kp.PCB_W, kp.PCB_L   # button field / contact-PCB footprint (rev6: 28x47, from kp.PCB_*)
KEY_FL_W, KEY_FL_L = kp.OV_W, kp.OV_L     # silicone overlay flange footprint / seal band (rev6: 30x53, from kp.OV_*)
# overlay interface, SOURCED from kp (do not re-type numbers):
KWIN_W, KWIN_L, KWIN_R = kp.WIN_W, kp.WIN_L, kp.WIN_R           # WINDOW opening through the panel (rev6: 25x48 R3)
# rev8: outer rebate REMOVED — the overlay laps PROUD onto the flat outer face (kp.LAP_* drives the
# overlay only; the case top no longer cuts a rebate, so no kp.REB_* re-export is needed here).
GL_W, GL_L, GL_R       = kp.GL_W, kp.GL_L, kp.GL_R             # GLAND centreline (rev6: 28x51 R4.5) = overlay bead centreline
GLAND_WIDE, GLAND_DEEP = kp.GLAND_WIDE, kp.GLAND_DEEP          # gland groove width (1.0) / depth UP into the panel (0.9)
KRING_W, KRING_L, KRING_R = kp.OV_W, kp.OV_L, kp.OV_R   # retainer clamp-ring = the overlay FLANGE footprint
# J4 harness relief in the retainer's PCB ledge (see cid_keypad_retainer.py). Land field measured
# off keypad/board/contact-pcb/contact-pcb.step: 4 lands X15.30..26.70, Y67.80..70.20 (case frame),
# 1.4x2.4 each. The board is ORDERED AND SHIPPED — this window moves, the board does not.
KJ4_CLR = 1.0                                           # margin around the land field
KJ4_X0, KJ4_X1 = 15.30 - KJ4_CLR, 26.70 + KJ4_CLR       # 14.30 .. 27.70
KJ4_Y0, KJ4_Y1 = kp.PCB_Y0 + 1.80 - KJ4_CLR, kp.PCB_Y0 + 4.20 + KJ4_CLR   # lands 1.80..4.20 behind the PCB front edge (were Y67.80..70.20 at PCB_Y0 66)
# Harness routes INBOARD (tmiller 2026-07-25), so this only has to clear the lands themselves —
# it does NOT cut out to the ledge's outer edge. The front support band keeps Y65.5..66.80.
                                        # (REV S17: the old case rib is gone, so the ring no longer runs wide to
                                        # back it — it now MATCHES the rev6 30x53 R4 overlay flange and backs the GL_W bead).
# THE small-screw SKU: 12x M2.5x8 brass pan head, self-tapped into printed posts (board standoffs, laser clip,
# bracket -> lid). Boss rules: vault "Memory - screw boss design for plastic and FDM parts".
M25_L       = 8.0                       # length under the head
M25_PILOT_D = 2.2                       # printed pilot (prints ~O2.0): drilled to O2.1 before assembly (BUILD)
M25_LEAD    = 0.3                       # 45deg lead-in at every pilot mouth (opens to O2.8)
M25_CLR_D   = 2.8                       # clearance bore: prints ~O2.7 = d + 0.1/side
M25_HEAD_D  = 5.0                       # pan head O (ISO 7045 dk max)

def m25_pilot(x, y, z, depth, down=False):
    """Cutter for one M2.5 self-tap pilot: mouth at z, running `depth` up into the part (down=True: down),
    with the 45deg lead-in at the mouth."""
    s, al = (-1, MX) if down else (1, MN)
    hole = Pos(x, y, z - s*0.1) * Cylinder(M25_PILOT_D/2, depth + 0.1, align=(C, C, al))
    r0, r1 = M25_PILOT_D/2, M25_PILOT_D/2 + M25_LEAD + 0.1                  # pilot / 0.1 past the mouth
    if down:
        return hole + Pos(x, y, z + 0.1) * Cone(r0, r1, M25_LEAD + 0.1, align=(C, C, MX))
    return hole + Pos(x, y, z - 0.1) * Cone(r1, r0, M25_LEAD + 0.1, align=(C, C, MN))

KEY_BOSS = [(10.0, kp.KEY_CY-31.6), (32.0, kp.KEY_CY-31.6), (10.0, kp.KEY_CY+31.9), (32.0, kp.KEY_CY+31.9)]  # 4 ceiling posts (Y64.7 / 128.2): front 1.0 behind the 2.0" module PCB / 0.1 ahead of the 58-long flange, rear webbed to the rear wall, their O5 M2.5 heads 0.1 off it
KEY_POST_R = 2.5                        # keypad ceiling post radius (O5 = 2.0 d)
KEY_BOSS_BOT = 23.0                     # post bottom = bracket-tab top (the M2.5 self-taps up into it)
KEY_TAB_WALL_MIN = 0.90                 # material ahead of a tab bore == preprint_check MIN_WALL
CPCB_W, CPCB_L, CPCB_T = kp.PCB_W, kp.PCB_L, kp.PCB_T   # contact PCB (rev6: 28x47x1.6, from kp.PCB_*)
CPCB_X0, CPCB_Y0 = kp.PCB_X0, kp.PCB_Y0                 # contact-PCB min corner (rev6: 7,62) — verify/render proxy origin
CPCB_BOT = kp.FINGERS - kp.PCB_T        # 21.9 — contact-PCB bottom (kp.FINGERS Z23.5 = PCB top; 1.4 below pips at rest)
CPCB_FIT = kp.FIT_CLR                   # 0.1/side. The retainer aperture was KEY_AP == PCB exactly (0.00 nominal):
                                        # an interference fit on an FDM part. The aperture carries the clearance, the pins locate.
CPCB_PIN_D, CPCB_PIN_FOOT_R = 2.0, 2.0  # 4x locating pins into the PCB's existing 2.2 holes; foot fuses each pin to the ledge
KEY_FLANGE_BOT = kp.FLANGE_BOT          # overlay flange bottom = bracket-ring clamp plane (rev15: 25.5, flange 2.0 thick; TOP at Z27.5 carries the bead)


# ===== FRONT DISPLAY — Waveshare 2inch LCD Module, 240x320 ST7789V (rev V; replaces the 1.9") =====
# case/hardware/2inch-lcd-module.stp, placed by lcd_module(): 58x35 PCB, PH2.0 8-pin side-entry header on
# its back at the FRONT end, mouth facing rearward. Its 4 M2 hex standoffs + screws come OFF; the bracket
# bears on the PCB back with a pin through each M2 hole. No pane and no cushion: the glass sits in a
# registration POCKET in the ceiling, SCR_SEAL_T under the pocket floor, and is SEALED to the lid with
# neutral-cure silicone adhesive round the panel edges. The opening is the active area at the glass,
# flaring 45deg to the face. Pocket, opening and bracket bearing heights are all read off the placed STEP
# (lcd_panel / lcd_active_face / lcd_mount_holes).
LCD_STEP       = "2inch-lcd-module.stp"
# mated PHR-8 plug rear face, measured from the header's closed back face: JST PH mated depth (9.6) for
# its 7.6-deep S8B-PH-K-S + 0.9 because this header body is 8.5 deep (reference/JST_PH_datasheet.pdf p.1/p.3)
DISP_PLUG_REAR = 10.5
DISP_PLUG_W    = 17.8                   # PHR-8 housing width B (datasheet p.3)
DISP_PLUG_L    = 6.85                   # PHR-8 housing length along the mating axis (datasheet p.3)
LCD_FRONT_GAP  = 0.2                    # module PCB front edge off the cavity front wall IY0
SCR_POCKET_D   = 1.0                    # glass registration pocket, up into the ceiling (floor Z28.5)
SCR_SEAL_T     = 0.2                    # silicone bond line, glass top -> pocket floor
SCR_POCKET_CLR = 0.1                    # pocket = panel outline + this per side
SCR_CORNER_RELIEF = 0.6                 # relief radius at each pocket corner (the square glass corners seat)
SCR_GLASS_Z    = IZ1 + SCR_POCKET_D - SCR_SEAL_T   # 28.3 — glass top

# One-piece screen + keypad BRACKET (cid_bracket): presses the module's PCB up by its 4 M2 holes and clamps
# the keypad flange. It screws to the 4 keypad posts (KEY_BOSS) plus 2 FRONT screen posts outboard of the
# module's 35-wide PCB, between the first two clamshell bosses (3 mm of plastic round each M2.5 in the tab).
SCR_POST   = [(0.4, 19.0), (41.6, 19.0)]   # front screen posts: 0.1 off the PCB edges (X3.5 / 38.5)
SCR_POST_R = 3.0                        # post radius (O6 = 2.4 d)
POST_ROOT_FILLET = 1.0                  # fillet where a ceiling post meets the ceiling / a wall
POST_RIB_T     = 1.2                    # post rib thickness: 3 perimeters at a 0.4 nozzle
POST_RIB_BOT   = KEY_BOSS_BOT + 1.5     # ribs stop 1.5 short of the post end (2/3 of the 4.5 post), as the cross-beams do
POST_RIB_R     = 0.5                    # rib root fillet into the ceiling
BRK_BOT    = kp.FINGERS - kp.PCB_T - 1.0   # 20.9 — bracket underside, ONE flat plane (prints flat)
LID_PILOT_TOP = BRK_BOT + M25_L + 0.4   # 29.3: screw tip (head on the bracket underside) + 0.4 -> 0.7 solid to the outer face

# laser (front -Y): full 3 mm wall kept (flat inner face = BOND land, T3). Aperture over the M88B
# TX/RX optics. Rev U: the module FACE BEARS ON THE PANE (placed by laser_module()).
LAS_CX, LAS_CZ = 21.5, 7.5   # REV S9: aperture recentred Z8->7.5 = the optics centre (RX was clipped)
LAS_W, LAS_H   = 25.0, 12.0             # aperture WIDER 22->25 in S9 (RX O10 right edge margin 2.3->3.8)
LAS_WIN_CHAMFER = 1.0                    # 45deg mud-shed chamfer on the OUTER aperture mouth (matches the screen face chamfer)
LAS_WIN_CORNER  = 2.0                    # rounded corners on the aperture (matches the screen window R2)
LAS_PANE_W, LAS_PANE_H = 31.0, 15.6     # pane (X6-37, Z0.2-15.8) x 1.5 thick
LAS_LAND_Y  = -0.5                      # seal-land plane (the old thin-wall inner face). ABSOLUTE — the
                                        # whole laser stack keys off this, NOT IY0, so thickening the
                                        # front wall (REV S15) does not move the pane/insert/module.
LAS_PANE_BACK = LAS_LAND_Y + 1.5               # 1.0 — pane inner face (T3: BONDED to the land, no gasket)
# laser MOUNT, printed into the base (rev U, tmiller: no insert, no silicone). The RX side is a rigid X-datum
# WALL (the boresight X reference) with a lip over the head's top edge; the floor carries a Z-datum CRADLE;
# the TX side is a floor-rooted spring BLADE whose nub + hook push the head onto BOTH datums. All of it bears
# on the head block, behind the slot the 1.5 pane drops through before it slides onto its land.
LAS_MNT_Y0  = IY0 + 1.5 + 0.3           # 4.8 — mount zone start (pane drop-in slot ahead of it)
LAS_MNT_Y1  = 12.0                      # blade + datum wall run on along the (0.5-smaller) body for stiffness
LAS_XDATUM  = 34.5                      # RX-side datum face: the module's right edge registers here
LAS_ZDATUM  = 0.95                      # cradle top: the head's underside registers here
LAS_SPRING_T = 1.6                      # spring blade thickness
LAS_PRELOAD  = 0.4                      # free nub / hook reach this far into the head: the blade's preload deflection
# REV T3 (fork C): the front-wall corner GUSSETS + the insert's two M2 WING screws are DELETED — the
# pane is BONDED to the land (no -Y clamp needed), so the front stops pinning the shell width.

# laser bay shared refs (base boss pads <-> the separate clip part)
LAS_X0, LAS_X1 = 7.0, 35.8              # old cradle-wall planes; still locate the clip boss pads
CLBY0, CLBY1 = LAS_PANE_BACK + 37.85, LAS_PANE_BACK + 42.85   # clip bridge / boss footprint in Y: over the module's short rear tail
SEAT_Z = 11.5                           # module SHORT-rear tail top = boss top = bridge underside
CLPAD_X0, CLPAD_X1 = LAS_X0 + 1.0, LAS_X1 - 1.0   # clip boss pads' inboard faces (the module tail X8.45..34.45 runs between)
BXL, BXR = CLPAD_X0 - (CLBY1 - CLBY0)/2, CLPAD_X1 + (CLBY1 - CLBY0)/2   # clip screw centres: as far in from the pad face as from its front/back -> 1.4 walls all round
assert BXL - M25_HEAD_D/2 >= WX0 and BXR + M25_HEAD_D/2 <= WX1, "clip screw heads must clear the cavity walls (WX0=%.1f / WX1=%.1f)" % (WX0, WX1)  # verify_fits doesn't model screw heads

# Rear charge contacts: four brass M2.5 x M25_L pan screws (the case's own) in a 2x2 square, each through a
# Keystone 4004 tin-plated brass solder lug (key4004.py, tab bent over the head, the lead wire soldered through its
# tab hole), driven from inside with thread sealant through a boss and the rear wall so their ends sit flush in
# the rear face. The square sits between the rear board standoffs, so a straight driver reaches every head. The
# charging clip (cid_charger) carries four Mill-Max 0868-0 spring pins (mm0868.py) on the same centres.
import mm0868 as MM
import key4004 as LUG
CHG_N    = 4
CHG_PINS = ("VBUS", "D-", "D+", "GND")   # J1 pins 1, 4, 5, 6
CHG_PTS  = [(17.0, 12.0), (25.0, 12.0), (17.0, 5.0), (25.0, 5.0)]   # (X, Z) on the rear face, per CHG_PINS
CHG_X, CHG_Z = 21.0, 8.5                 # square centre: case centreline
CHG_CLR  = 0.1                           # fit clearance per side
CHG_COMP = MM.PISTON_MID                 # plunger travel with the clip seated (rated mid stroke)
CHG_BOSS_Y = OY1 - M25_L + LUG.G        # boss face: the lug sits between it and the screw head
CHG_BOSS_GAP = 0.4                       # boss pad edge past the lug rings


def chg_lug(x, z):
    """Keystone 4004 on the contact screw at (x, z): ring on the boss, tab bent over the head, pointing away
    from the square's centre (top row up, bottom row down)."""
    lug = LUG.bent() if z > CHG_Z else Rotation(0, 0, 180) * LUG.bent()
    return Pos(x, CHG_BOSS_Y, z) * (Rotation(90, 0, 0) * lug)
# charging clip: a sleeve over the rear end, end face seated on the rear face, two snap arms whose
# bumps drop into the rear pair of bottom screw counterbores
CLIP_WALL = 2.4                          # sleeve wall = snap-arm root thickness
CLIP_OPEN_Y = 113.5                      # sleeve open end
CLIP_TOP_Y = 127.0                       # top wall starts here, clear of the keypad overlay lap
CLIP_ARM_W, CLIP_ARM_SLOT = 5.0, 0.6     # snap arm width, slot round it
CLIP_ARM_TIP_T = 1.2                     # arm thickness at the tip (tapers from CLIP_WALL)
CLIP_BUMP_H = 1.1                        # bump height above the sleeve's inner face (1.0 into the counterbore)
CLIP_BUMP_W = 2.0                        # bump width across the arm
CLIP_PRELOAD = 0.1                       # bump hold face sits this far past the counterbore wall
CLIP_HOLD_DEG = 40.0                     # bump hold face off the arm (under 45: prints without support)
CLIP_CORD_Z = (2.0, 6.0)                 # lanyard cord channel band
# clamshell screws — BOTTOM-UP (REV S5): 10x M3 x 25 brass, heads flush in the base's bottom-face
# counterbores, O3.4 shafts up the rails, into M3 brass heat-set inserts in the TOP's parting face.
# M3 heat-set insert hole (McMaster 94459A140). FDM prints holes UNDERSIZE + rougher than the injection
# spec, so target CNC Kitchen's FDM sweet spot for M3 (printed 4.1-4.25; vertical min 4.2) rather than
# McMaster's O4.0 injection max: a too-tight hole displaces excess plastic and BULGES the flat parting
# SEAL land (-> leak). Was a flat 4.0 CAD (~3.85 printed on a +-0.1 printer — too tight).
INSERT_TARGET   = 4.2                   # target PRINTED hole O (CNC Kitchen M3 FDM sweet spot)
INSERT_FDM_COMP = 0.10                  # coupon-confirmed 2026-09-23: 4.3 CAD sets flush + un-bulged in ABS (insert_coupon.py). Mirrors BOSS_FDM_COMP.
INSERT_D = INSERT_TARGET + INSERT_FDM_COMP   # 4.3 CAD
CLEAR_D  = 3.4                          # base shaft clearance for the M3x20 clamshell screw
INSERT_DEPTH = 7.2                      # 5.7 insert + 1.5 relief WELL (S10; McMaster min material 6.5)
CB_D, CB_DEPTH = 6.0, 5.0               # bottom-face CB for the M3 head (O6 fits the O5.5 socket-cap head). REV S15 (tmiller "inset by another 2-5mm"): CB 2->5 deep so the 3 mm head sits ~2 recessed; also SHORTENS the screw M3x25 -> M3x20 SOCKET-cap = McMaster 90349A107 (brass, in-stock), retiring the Accu vendor exception
SCREW_X = [OX0+4.5, OX1-4.5]            # REV S10: rail-CENTRED (-5.0 / 47.0) -> 2.14 mm insert walls
SCREW_Y = [6.0 + i * (OY1 - 23.0) / 4 for i in range(5)]   # EVEN gaps (28.2); ends fixed by the corner seal + lanyard tunnel (last = OY1 - 17)

# REV T3 (fork C): the REV T2 side-rail NECKING (scallops) is RETIRED. With the laser insert off the
# corners the cavity shrank to the board/battery, so the shell is SMOOTH-UNIFORM (flat outer faces,
# uniform SIDE_RAIL 9.0) — no scallops, no grip flutes (tmiller: rectangular + smooth over fluted).
# The Ø9 screw bosses now exactly fill the 9.0 rail, so they sit flush (nothing proud > the wall).

# lanyard — DIAGONAL CORNER TUNNEL (REV S4c, decoded from tmiller's SOLID.stp): a horizontal Ø5
# tunnel at Z4 runs 45 deg across the REAR-LEFT corner (side-face oval ~Y116 -> rear-face oval ~X2);
# cord loops around the corner post and ties OUTSIDE, entirely below the parting = zero seal
# interaction. An interior triangular filler wall keeps >=1.2 around the tunnel.
# (History: proud lug REV B-D -> flush cord staple REV E -> this tunnel.)
LAN_AX_PT = (OX0 + 6.26, OY1 - 5.76, 4.0)    # keyed to the rear-left corner; moved IN 2 mm (tmiller); the waterproof wall is made >=3 mm by REINFORCING the inside (see cid_base), NOT by moving the tunnel — the loop stays where it's useful
LAN_TUN_R = 2.5                    # Ø5; was Ø6 (tmiller 2026-07-27). Shrinking the bore only ADDS wall around it, so the >=1.2 filler and >=3.0 cavity standoff above both gain margin.

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)
C, MN, MX = Align.CENTER, Align.MIN, Align.MAX


def box(x0, y0, z0, x1, y1, z1):
    return Pos(x0, y0, z0) * Box(x1-x0, y1-y0, z1-z0, align=(MN, MN, MN))


def _outline():
    """T3 SMOOTH outer footprint (2D): a plain OXxOY rounded-rect (CORNER_R). REV T2's side scallops
    are RETIRED — with the laser insert off the corners the cavity shrank to the board and the shell is
    uniform, so the outer faces are FLAT (smooth-rectangular, tmiller fork C). make_shell fillets the
    top/bottom rims (EDGE_R)."""
    return Pos((OX0+OX1)/2, (OY0+OY1)/2) * RectangleRounded(OX1-OX0, OY1-OY0, CORNER_R)


def cavity_2d():
    """Cavity footprint (2D): 3 mm side walls, minus a BOSS_R boss round each clamshell screw, every
    boss-to-wall junction and cavity corner filleted BOSS_FILLET."""
    cav = Pos((WX0+WX1)/2, (IY0+IY1)/2) * Rectangle(WX1-WX0, IY1-IY0)
    for sx in SCREW_X:
        for sy in SCREW_Y:
            cav -= Pos(sx, sy) * Circle(BOSS_R)
    return fillet(cav.vertices(), radius=BOSS_FILLET)


def parting_rib_2d():
    """Parting rib footprint: PRIB_W wide, 0.75 outboard of the cavity edge, so it loops INBOARD of every screw."""
    return offset(cavity_2d(), 0.75 + PRIB_W) - offset(cavity_2d(), 0.75)


def gasket_2d():
    """Parting gasket = the parting land: outer outline minus the cavity and the 10 screw holes."""
    g = _outline() - cavity_2d()
    for sx in SCREW_X:
        for sy in SCREW_Y:
            g -= Pos(sx, sy) * Circle(CLEAR_D/2)
    return g


def make_shell():
    """The smooth outer envelope, hollowed — both halves intersect their side of PART_Z."""
    outer = extrude(Pos(0, 0, OZ0) * _outline(), amount=OZ1-OZ0)
    outer = fillet(outer.edges().group_by(Axis.Z)[0], radius=EDGE_R)      # bottom rim
    outer = fillet(outer.edges().group_by(Axis.Z)[-1], radius=EDGE_R)     # top rim
    return outer - extrude(Pos(0, 0, IZ0) * cavity_2d(), amount=IZ1-IZ0)


HW_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "hardware"))


@functools.lru_cache(maxsize=None)
def laser_module():
    """The JRT M88B laser, placed in the case frame: optics to the front window (a 180deg yaw about its own bbox
    centre — a plain translate fits the cavity just as well with the optics BACKWARDS), face on the pane."""
    c = (21.4, 25.4, 7.5)
    raw = Pos(*c) * Rotation(0, 0, 180) * Pos(-c[0], -c[1], -c[2]) * (Pos(17.6, 45, 7.5) * import_step(os.path.join(HW_DIR, "JRT-M88b.stp")))
    return Pos(0, LAS_PANE_BACK - raw.bounding_box().min.Y, 0) * raw


@functools.lru_cache(maxsize=None)
def lcd_module():
    """The 2.0" LCD STEP placed in the case frame AS INSTALLED (its 4 hex standoffs + 4 screws removed): glass up
    at SCR_GLASS_Z, centred on X21, PH2.0 header end to the FRONT (-Y), PCB front edge LCD_FRONT_GAP off the
    front wall. Shared by every consumer."""
    raw = import_step(os.path.join(HW_DIR, LCD_STEP))
    b = raw.bounding_box()
    fasteners = [s for s in raw.solids() if max(s.bounding_box().size.X, s.bounding_box().size.Y) < 3.6 and s.bounding_box().size.Z > 5.9]
    assert len(fasteners) == 8, "expected 4 standoffs + 4 screws in %s, found %d" % (LCD_STEP, len(fasteners))
    kept = Compound([s for s in raw.solids() if s not in fasteners])
    return Pos(21.0 - (b.min.Y + b.max.Y) / 2, IY0 + LCD_FRONT_GAP + b.max.X, SCR_GLASS_Z - b.max.Z) * (Rotation(0, 0, -90) * kept)


def lcd_panel():
    """The glass panel solid (the module's top-most solid)."""
    return max(lcd_module().solids(), key=lambda s: s.bounding_box().max.Z)


@functools.lru_cache(maxsize=None)
def lcd_glass_bb():
    """The panel outline read off the STEP through the pocket depth. The lid pocket is this + SCR_POCKET_CLR;
    the water-test stand-in blank is cut to it."""
    bb = None
    for z in (IZ1 + 0.05, (IZ1 + SCR_GLASS_Z) / 2, SCR_GLASS_Z - 0.05):
        b = section(lcd_panel(), Plane.XY.offset(z)).bounding_box()
        bb = b if bb is None else bb.add(b)
    return bb


def lcd_active_face():
    """The active (viewing) area: the panel's largest upward planar face."""
    return max((f for f in lcd_panel().faces() if f.geom_type == GeomType.PLANE and f.normal_at().Z > 0.99),
               key=lambda f: f.area)


def contact_pcb():
    """The keypad contact PCB in the case frame: its routed R3.0 corners and its 4 O2.2 mounting holes, where the
    bracket's locating pins pass."""
    pcb = Pos(CPCB_X0 + CPCB_W / 2, CPCB_Y0 + CPCB_L / 2, CPCB_BOT) * extrude(RectangleRounded(CPCB_W, CPCB_L, kp.PCB_CR), CPCB_T)
    for hx, hy in kp.PCB_HOLES:
        pcb -= Pos(hx, hy, CPCB_BOT - 0.1) * Cylinder(kp.PCB_HOLE_D / 2, CPCB_T + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return pcb


LCD_HOLE_D = 2.0                        # the module PCB's 4 M2 mounting holes (2D drawing + STEP)


@functools.lru_cache(maxsize=None)
def lcd_mount_holes():
    """[(x, y), ...] centres of the module PCB's 4 M2 holes, and the PCB's bounding box (min.Z = its back face,
    the bracket's bearing plane)."""
    pcb = max(lcd_module().solids(), key=lambda s: s.bounding_box().size.X * s.bounding_box().size.Y)
    cs = {(round(e.arc_center.X, 2), round(e.arc_center.Y, 2))
          for e in pcb.edges() if e.geom_type == GeomType.CIRCLE and abs(e.radius - LCD_HOLE_D / 2) < 0.01}
    assert len(cs) == 4, "expected 4 M2 holes in the %s PCB, found %d" % (LCD_STEP, len(cs))
    return sorted(cs), pcb.bounding_box()


WALL_MIN_PERIMETERS = 2
WALL_NOZZLE         = 0.4


def _wall_report(name, part):
    """WARN-ONLY wall-thickness report (tmiller 2026-07-26: warn first, don't fail yet).

    fdm_check.py scans unsupported OVERHANGS and nothing else, so "fdm printability: clean"
    has never said anything about wall thickness — a sub-perimeter wall could always ship
    silently. This closes that blind spot without blocking the build.

    Read the number with care. augura samples the surface, so a wall that tapers to nothing at
    a tangent or feather edge reports whatever its closest sample got, NOT a structural wall
    (the mould core reads 0.10 mm this way; the real rib is 1.3 mm falling to a knife edge, and
    the printed cap's 0.30 mm is its knurl scallop). Treat a finding as a prompt to go measure,
    not as a defect. That is exactly why this warns instead of asserting."""
    try:
        import augura
    except ImportError:
        return
    try:
        mw = augura.min_wall_thickness(part)
        hits = augura.find_thin_walls(part, nozzle=WALL_NOZZLE,
                                      min_perimeters=WALL_MIN_PERIMETERS)
    except Exception as exc:
        print(f"wall {name}: check unavailable ({exc})")
        return
    limit = WALL_MIN_PERIMETERS * WALL_NOZZLE
    if not hits:
        print("wall %s: min %.3f mm, clear of %d perimeters (%.2f mm)"
              % (name, mw if mw else float("nan"), WALL_MIN_PERIMETERS, limit))
        return
    print("wall %s: WARN min %.3f mm < %.2f mm (%d perimeters at a %.1f nozzle) — %d finding(s); "
          "verify whether it is a real wall or a feather edge before acting"
          % (name, mw if mw else float("nan"), limit, WALL_MIN_PERIMETERS, WALL_NOZZLE, len(hits)))


def finish(name, part, print_up=None, fdm_waivers=()):
    """Export STEP + high-res STL and report volume. (0.02 rad angular tolerance keeps
    O3-O8 features round without 20 MB files; STEP is exact regardless.)

    print_up: the part's PRINT-UP direction in model space (e.g. (0,0,-1) for a part printed
    outer-face-down per BUILD.md). When given, run the FDM unsupported-overhang gate
    (fdm_check.py, repo root — added 2026-07-22 after the keypad rebate ledge drooped on the
    bed) and FAIL the build on unwaived findings. Parts adopt by adding the arg to their call."""
    if print_up is not None:
        sys.path.insert(0, os.path.normpath(
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")))
        from fdm_check import unsupported_overhangs
        _fdm, _wvd = unsupported_overhangs(part, print_up, waivers=fdm_waivers)
        for _r in _wvd:
            print(f"fdm {name}: waived {_r}")
        for _r in _fdm:
            print(f"fdm {name}: FLAG {_r}")
        assert not _fdm, f"{name}: unsupported planar overhang(s) in print orientation — fix or waive"
        print(f"fdm printability: {name} clean in its print orientation")
        _wall_report(name, part)
    export_step(part, os.path.join(OUT, name + ".step"))   # STEP only (tmiller: print-prep is 3MF, no STLs)
    if print_up is None:
        print(f"note {name}: no print_up declared — no FDM gate")
    print("%-20s volume mm^3: %10.1f" % (name, part.volume))
    return part
