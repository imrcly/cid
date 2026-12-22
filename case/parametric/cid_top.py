"""
CID case — TOP half (cid_top.step).  Lid: keypad window + perimeter gland, screen opening + glass
registration pocket, the one-piece bracket's 6 ceiling posts, heat-set insert pockets.

CHANGELOG (top-relevant; layout-level history in cid_params.py):
  REV R  — keypad -> INTERNAL RETAINER: per-button CONICAL holes (buttons poke ~0.8 proud of the
           FLUSH panel — no recess, mud/water would trap; outer lips countersunk to shed debris);
           DOUBLE SEAL on the panel inner face (case rib ~30% squeeze + silicone bead gland);
           external divided cover-frame bezel DELETED.
  REV S  — screen window -> pressure-mount: plain aperture, flat inner face = the gasket land
           (rabbet/groove/bond gone). Four ceiling BOSSES to Z21.55 clamp OLED + insert + pane
           stack with 4x M2 up through the insert tabs + the OLED's own corner holes.
  REV S2 — proud screen guard rim DELETED (the pane sits 3.25 deep — the panel IS the drop
           guard; the rim also made parting-face-up printing impossible). Boss clamp plane
           -0.25 -> glass gap 0.40 (0.15 was inside cast-acrylic thickness tolerance).
  REV S5 — registration pins PRINTED into this half (chamfer-tipped, support-free); M3
           heat-set insert POCKETS in the parting face (screws come up from the base).
  REV S6 — keypad field +7 rearward; retainer held by FOUR ceiling posts (pairs tied by
           cross-beams — no lone stalactites), all outside the seal loop (nothing pierces it).
  REV S6b— all M2 pilots deepened -> ONE screw SKU (M2x8) everywhere.
  REV S7 — the laser hold-down ceiling fin DELETED (the laser is fully retained in the base).
  REV S10— insert pockets deepened 6.0 -> 7.2 (1.5 relief well for the displaced-plastic burr;
           McMaster 94459A140: 5.7 long, min material 6.5; pocket top Z26.2 leaves 3.8 solid
           to the smooth outer face).
  REV S17— keypad REWIRED to the sealed OVERLAY (geometry from keypad/keypad_params.py): per-button
           conical holes + double seal (bead gland + case rib) DELETED; now ONE window (bumps poke
           through) + outer rebate (flush lip) + ONE perimeter gland cut UP into the panel for the
           overlay's flange-top bead. Retainer posts + cross-beams unchanged.
  REV T  — SCREEN 1.5" OLED -> 1.69" LCD module. The 1.69 is BACK-MOUNT (glass overhangs its 4 holes),
           so the 4 OLED ceiling standoffs are DELETED; the bonded pane is resized 40x37 -> 31x36 (same
           insert-from-inside lip+chamfer), and 4 ceiling POSTS are added for the new cid_screen_retainer,
           which clamps the module's back bosses onto the window/cushion. Keypad interface unchanged.

PRINT: parting-face-up (the outer face is FLAT = full first-layer contact). The keypad + screen
apertures and the internal bosses/pins become standing towers in this orientation.
"""
from cid_params import *

top = make_shell() & box(OX0-5, OY0-5, PART_Z, OX1+5, OY1+5, OZ1+5)

# --- keypad: sealed OVERLAY interface + 4 retainer posts ---------------------------------------
# REV S17 (sealed elastomer overlay; ALL geometry from keypad/keypad_params.py via cid_params): the
# per-button conical holes + the double seal (bead-gland-DOWN + case rib) are GONE — buttons no longer
# pierce the waterproof face. ONE window through the panel (bumps poke up) + a FLAT outer face (the
# overlay laps PROUD onto it — rev8, was a rebate) + ONE perimeter GLAND cut UP into the panel
# (the overlay's flange-TOP bead seals into it — up into SOLID, not down into the cavity: the old bug).
top = top - (Pos(KEY_CX, KEY_CY, IZ1-0.1) * extrude(RectangleRounded(KWIN_W, KWIN_L, KWIN_R), amount=(OZ1+0.1)-(IZ1-0.1)))   # WINDOW straight through the panel
# KEYPAD-window OUTER-RIM chamfer (tmiller 2026-07-24): MIRROR of the overlay's corner-6 seam chamfer.
# The two bevels (this + the overlay's) open the keypad<->case seam into a V that sheds mud/debris
# instead of packing a sharp crevice; the inboard bead gland stays the watertight seal. Funnel widening
# KWIN_CH_WIDE per side over KWIN_CH_DEEP up to the outer face (same build as the screen-window chamfer).
KWIN_CH_WIDE, KWIN_CH_DEEP = kp.LAP_OFF + kp.FIT_CLR, kp.SEAM_D   # = the overlay's outboard seam diagonal (keypad_params)
_kf = (KWIN_CH_DEEP + 0.1) / KWIN_CH_DEEP   # carry the diagonal 0.1 past the face so it lands exactly on WIDE at OZ1
top = top - loft([Pos(KEY_CX, KEY_CY, OZ1 - KWIN_CH_DEEP) * RectangleRounded(KWIN_W, KWIN_L, KWIN_R),
                  Pos(KEY_CX, KEY_CY, OZ1 + 0.1) * RectangleRounded(KWIN_W + 2*KWIN_CH_WIDE*_kf, KWIN_L + 2*KWIN_CH_WIDE*_kf, KWIN_R + KWIN_CH_WIDE*_kf)])
# rev8: NO outer rebate. The overlay now laps PROUD onto the FLAT outer face (keypad_params LAP_*), so the
# outer face stays flat and prints; the old 0.4-deep rebate ledge was a 1.5 mm print undercut (mirror of
# the mould-cavity lip). Panel web improves: 2.5 - 0.9 gland = 1.6 (was 1.2 with the rebate).
_gland = (RectangleRounded(GL_W+GLAND_WIDE, GL_L+GLAND_WIDE, GL_R+GLAND_WIDE/2)
          - RectangleRounded(GL_W-GLAND_WIDE, GL_L-GLAND_WIDE, max(GL_R-GLAND_WIDE/2, 0.3)))       # 1.0-wide ring on the GL centreline (38x51 R4.5)
top = top - (Pos(KEY_CX, KEY_CY, IZ1-0.1) * extrude(_gland, amount=GLAND_DEEP+0.1))                # perimeter GLAND cut UP into the panel (overlay flange-top bead seals here)
def _post(px, py, r):
    """A ceiling post down to the bracket-tab plane KEY_BOSS_BOT, its root filleted into the ceiling."""
    f = POST_ROOT_FILLET
    p = Pos(px, py, IZ1) * Cylinder(r, IZ1-KEY_BOSS_BOT, align=(C, C, MX))
    return p + (Pos(px, py, IZ1-f) * Cylinder(r+f, f, align=(C, C, MN)) - Pos(px, py, IZ1-f) * Torus(r+f, f))

def _rib(px, py, dx, dy, length, slope_from=None):
    """A rib from a post's axis out along (dx, dy): POST_RIB_T thick, POST_RIB_BOT up to the ceiling, its root
    filleted into the ceiling. A brace runs 0.5 into the wall it ties to; slope_from=<post radius> makes it a
    gusset instead, its lower edge rising from the post surface to meet the ceiling at its far end."""
    t, r, h = POST_RIB_T, POST_RIB_R, IZ1 + 0.1 - POST_RIB_BOT
    sec = Pos(0, POST_RIB_BOT + h/2) * Rectangle(t, h)                     # section: x across the rib, y = Z
    sec += Pos(0, IZ1 - r/2) * Rectangle(t + 2*r, r) - Pos(-(t/2 + r), IZ1 - r) * Circle(r) - Pos(t/2 + r, IZ1 - r) * Circle(r)
    rib = extrude(Plane(origin=(px, py, 0), x_dir=(-dy, dx, 0), z_dir=(dx, dy, 0)) * sec, amount=length)
    if slope_from is not None:
        m = (IZ1 - POST_RIB_BOT) / (length - slope_from)
        cut = Polyline((slope_from, POST_RIB_BOT), (length + 1, IZ1 + m), (length + 1, POST_RIB_BOT - 1), (slope_from, POST_RIB_BOT - 1), close=True)
        rib -= extrude(Plane(origin=(px, py, 0), x_dir=(dx, dy, 0), z_dir=(dy, -dx, 0)) * make_face(cut), amount=t/2 + r + 0.5, both=True)
    return rib

for (bx, by) in KEY_BOSS:                # 4 keypad ceiling posts (-> Z23)
    top = top + _post(bx, by, KEY_POST_R)
    if by > KEY_CY:                      # rear pair: tie into the rear wall with a filleted web (smooth, no crevice)
        _web = (Pos(bx, (by+IY1+0.5)/2) * Rectangle(2*KEY_POST_R, IY1+0.5-by)
                + Pos(bx, IY1+0.5) * Rectangle(2*KEY_POST_R+4*POST_ROOT_FILLET, 1.0))
        _web = fillet(_web.vertices().filter_by_position(Axis.Y, IY1-0.01, IY1+0.01), radius=POST_ROOT_FILLET)
        top = top + Pos(0, 0, KEY_BOSS_BOT) * extrude(_web, amount=IZ1-KEY_BOSS_BOT)
top = top + box(10.0, KEY_BOSS[0][1]-1.5, 24.5, 32.0, KEY_BOSS[0][1]+1.5, IZ1)   # front cross-beam (ties the pair + ceiling)
top = top + box(10.0, KEY_BOSS[2][1]-1.5, 24.5, 32.0, IY1, IZ1)                  # rear cross-beam, merged into the rear wall

# --- screen: the 2.0" LCD sealed to the lid (rev V) ------------------------------------------------
# A registration POCKET up into the ceiling = the panel outline read off the STEP + SCR_POCKET_CLR; the
# glass bonds to its floor with silicone adhesive round the panel edges. The opening is the active area
# at the pocket floor, flaring 45deg to the face (sheds mud, keeps the edge pixels visible off-axis).
_pz = IZ1 + SCR_POCKET_D
_pb = lcd_glass_bb()
_pw, _pl = _pb.size.X + 2*SCR_POCKET_CLR, _pb.size.Y + 2*SCR_POCKET_CLR
_pocket = Pos(_pb.center().X, _pb.center().Y) * Rectangle(_pw, _pl)
for _sx in (-1, 1):                                                   # corner reliefs: a printed inside corner is never
    for _sy in (-1, 1):                                               # sharp, and the glass corners are
        _pocket += Pos(_pb.center().X + _sx*_pw/2, _pb.center().Y + _sy*_pl/2) * Circle(SCR_CORNER_RELIEF)
top = top - Pos(0, 0, IZ1 - 0.1) * extrude(_pocket, amount=SCR_POCKET_D + 0.1)
_ab = lcd_active_face().bounding_box()          # the vendor face is a 0.01deg-skewed quad; square it to its own extents
assert all(min(abs(v.X - _ab.min.X), abs(v.X - _ab.max.X)) < 0.02 and min(abs(v.Y - _ab.min.Y), abs(v.Y - _ab.max.Y)) < 0.02
           for v in lcd_active_face().vertices()), "active area is not a rectangle to 0.02 mm"
_aa = Pos(_ab.center().X, _ab.center().Y, _pz) * Rectangle(_ab.size.X, _ab.size.Y)
_rise = OZ1 + 0.1 - _pz
_lip = extrude(_aa.moved(Location((0, 0, -0.2))), amount=0.3, dir=(0, 0, 1))            # exact active area, overlapping the pocket
_flare = extrude(_aa.moved(Location((0, 0, 0.1))), amount=_rise - 0.1, dir=(0, 0, 1), taper=-45)   # 45deg to the face
top = top - (_lip + _flare)                                                              # ONE cutter: no coplanar faces left behind
for (px, py) in SCR_POST:                # 2 front screen posts, beside the module's front corners
    top = top + _post(px, py, SCR_POST_R)

# RIBS: every post braced outboard into its side wall. Nothing points at the LCD (1.0 off the front keypad posts)
# or the keypad flange (0.1 off them); the cross-beams already brace the keypad pairs inboard.
for (px, py) in KEY_BOSS + SCR_POST:
    _s = -1 if px < KEY_CX else 1
    top = top + _rib(px, py, _s, 0, (px - WX0 if _s < 0 else WX1 - px) + 0.5)
for (px, py) in SCR_POST:
    top = top + _rib(px, py, 0, -1, py - IY0 + 0.5)                                  # forward, through the insert boss into the front wall
    top = top + _rib(px, py, 0, 1, SCR_POST_R + 3.5, slope_from=SCR_POST_R)        # rearward gusset

# screen keep-out: the glass hangs below the ceiling beside the outboard screen posts; no post-root fillet may reach it
_gb = lcd_panel().bounding_box()
top = top - box(_gb.min.X - SCR_POCKET_CLR, _gb.min.Y - SCR_POCKET_CLR, _gb.min.Z - SCR_POCKET_CLR,
                _gb.max.X + SCR_POCKET_CLR, _gb.max.Y + SCR_POCKET_CLR, IZ1 + 0.05)

for (px, py) in KEY_BOSS + SCR_POST:     # M2.5 self-tap pilots up into every post
    top = top - m25_pilot(px, py, KEY_BOSS_BOT, LID_PILOT_TOP - KEY_BOSS_BOT)

# keypad flange keep-out: no lid material (e.g. a post-root fillet) may reach into the flange's space
top = top - Pos(KEY_CX, KEY_CY, KEY_FLANGE_BOT - 0.1) * extrude(RectangleRounded(KEY_FL_W + 0.2, KEY_FL_L + 0.2, kp.OV_R + 0.1), amount=IZ1 - KEY_FLANGE_BOT + 0.1)

# --- lid running-edge chamfer: ceiling-to-side-wall, both sides, full length (stiffens the lid face) -------
_cw, _cd = LID_EDGE_CH
for _wx, _s in ((WX0, 1), (WX1, -1)):
    _tri = Polyline((_wx - _s*0.1, IZ1 + 0.1), (_wx + _s*_cw, IZ1 + 0.1), (_wx + _s*_cw, IZ1), (_wx, IZ1 - _cd), (_wx - _s*0.1, IZ1 - _cd), close=True)
    top = top + Plane.XZ.offset(-IY0) * extrude(make_face(_tri), amount=-(IY1 - IY0))

# --- heat-set insert pockets (clamshell screws thread up into these) ---------------------------
for sx in SCREW_X:
    for sy in SCREW_Y:
        top = top - (Pos(sx, sy, PART_Z-0.1) * Cylinder(INSERT_D/2, INSERT_DEPTH+0.1, align=(C, C, MN)))

finish("cid_top", top, print_up=(0, 0, -1))   # printed parting-face-UP = outer face on the bed
