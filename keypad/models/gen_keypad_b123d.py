"""
CID silicone keypad — PRODUCTION build123d model.  (rev 6: SEALED ELASTOMER OVERLAY)

REPLACES the rev4 internal through-panel dome model. Every geometry number here comes
from keypad/keypad_params.py (the single source of truth — imported as KP below). NO
button/seal/Z dimension is hardcoded; only pure construction "glue" values that the module
does not define (EPS, the junction bevel, the glyph sizes) are named constants here.

Architecture: ONE continuous silicone overlay whose OUTER face IS the waterproof skin — no
per-button holes pierce the case face. Over each button the skin rises into a proud
spherical-cap BUMP; UNDER it a SOLID drafted PLUNGER (widest at the skin, narrowing to the
conductive CONTACT FACE, Ø 2*KP.contact_r) bridges the PCB comb at 1.4 mm stroke. The travel
comes from the KP.SKIN_T skin flexing, so the plunger has no internal voids at all — nothing
to trap the mould core, and nothing to cast around. ONE perimeter BEAD sits on the flange TOP
and pokes UP into the case gland.

FRAME: built in the keypad LOCAL frame (flange bottom = Z0). case Z = local Z + KP.OFFSET_Z(26.5);
case XY = local XY + (KP.OFFSET_X, KP.OFFSET_Y) = (4, 62). The case fit-check and the casting
mould both import this local-frame STEP and place it at Pos(4, 62, 26.5). Local Z datums,
derived from KP:
  flange bottom 0.0 | flange top / seal 1.0 | flush face 3.5 | contact rest -1.6 | fingers -3.0

Run:  C:/Users/tmiller/b123dv/Scripts/python.exe keypad/models/gen_keypad_b123d.py
Out (keypad/models/): cid_keypad_b123d.step, cid_keypad_section.svg
"""
import os, sys
from build123d import *

# ---- import the SINGLE SOURCE OF TRUTH (keypad/keypad_params.py) ------------
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..")))
import keypad_params as KP

OUT = HERE
C = Align.CENTER

# ===========================================================================
# LOCAL frame — derive every Z datum from KP (case Z = local Z + OFFSET_Z)
# ===========================================================================
OZ = KP.OFFSET_Z
Z_FLBOT   = KP.FLANGE_BOT   - OZ   # 0.0   flange bottom (retainer clamp plane)
Z_SEAL    = KP.PANEL_INNER  - OZ   # 1.0   flange top = seal plane = mould parting plane
Z_FLUSH   = KP.PANEL_OUTER  - OZ   # 3.5   panel outer / flush face (skin top, bump base)
Z_CONTACT = KP.CONTACT_REST - OZ   # -1.6  conductive contact-face tip at REST
Z_FINGERS = KP.FINGERS      - OZ   # -3.0  PCB fingers (reference only; pip lands here at stroke)

# keypad datum in the LOCAL frame — window / gland / overlay are all centred here
KC_X, KC_Y = KP.KEY_CX - KP.OFFSET_X, KP.KEY_CY - KP.OFFSET_Y   # (17.0, 23.5)

# ---- construction "glue" thicknesses NOT defined by the module -------------
FIT_CLR   = KP.FIT_CLR  # fit clearance per side into the window (migrated to KP 2026-07-25)
SKIN_T    = KP.SKIN_T   # continuous outer-skin (waterproof membrane) thickness
WALL_T    = KP.WALL_T   # window-perimeter riser-wall thickness (migrated to KP 2026-07-25)
EPS       = 0.02   # boolean-robustness overlap

Z_SKIN_BOT = Z_FLUSH - SKIN_T        #  1.5  skin underside = plunger top = cavity top


# ---- tiny algebra helpers (LOCAL frame; centred on the keypad datum) -------
def rrect(w, l, r, z0, z1, cx=KC_X, cy=KC_Y):
    """Rounded-rect prism centred (cx,cy), spanning z0..z1."""
    return Pos(cx, cy, z0) * extrude(RectangleRounded(w, l, r), z1 - z0)

def cyl(cx, cy, z0, z1, r):
    return Pos(cx, cy, (z0 + z1) / 2) * Cylinder(r, z1 - z0)

def cone(cx, cy, z0, z1, rb, rt):
    return Pos(cx, cy, (z0 + z1) / 2) * Cone(rb, rt, z1 - z0, align=(C, C, C))

def cap(cx, cy, dia, proud, base_z):
    """Spherical-cap bump: base Ø `dia` at base_z, protruding `proud` (base embedded EPS)."""
    r = dia / 2.0
    R = (r * r + proud * proud) / (2 * proud)     # sphere radius through rim + apex
    cz = base_z + proud - R
    sph  = Pos(cx, cy, cz) * Sphere(R)
    keep = Pos(cx, cy, base_z + proud / 2 - EPS) * Box(dia + 2, dia + 2, proud + 2 * EPS)
    return sph & keep


# ===========================================================================
# 1) CONTINUOUS SKIN  (flange ring + window riser wall + flush skin + proud mud-lap ring)
#    Build the solid blank, then HOLLOW the button cavity from below so the skin
#    is a real ~1 mm membrane — NOT the mockup's solid window block.
# ===========================================================================
flange = rrect(KP.OV_W, KP.OV_L, KP.OV_R, Z_FLBOT, Z_SEAL)                       # 40x53 R4, Z0..1
plug_w, plug_l, plug_r = KP.WIN_W - 2 * FIT_CLR, KP.WIN_L - 2 * FIT_CLR, KP.WIN_R - FIT_CLR
plug   = rrect(plug_w, plug_l, plug_r, Z_SEAL - EPS, Z_FLUSH)                    # fills window, ~1..3.5
# PERIMETER MUD-LAP RING (rev 11): the lip rings the window and MITRES into the case rather than lapping
# onto / sealing against its face. INNER wall = a 45deg mud-shed ramp (drafted below); OUTER wall = one
# steep ~47deg diagonal (the seam-outboard FILL below) that mates the case window-rim chamfer. Seal is
# unchanged (bead/gland, inboard). Build the proud outer block, then chamfer ONLY its top-outer edge
# (near-full 45deg so the outboard diagonal runs straight into the flat top -- no proud outer wall left
# to notch against). The inner-wall ramp is cut next.
lap_o = rrect(KP.LAP_W, KP.LAP_L, KP.LAP_R, Z_FLUSH, Z_FLUSH + KP.LAP_PROUD)     # proud rim outer block
lap_o = chamfer(lap_o.edges().group_by(Axis.Z)[-1], KP.LAP_PROUD * 0.95)          # top-outer: near-full 45deg bevel so the outboard diagonal runs straight into the flat top (no proud outer wall / notch)
# (bottom-outer chamfer removed: the seam-outboard FILL below now forms this whole face as one diagonal)
# INBOARD 45deg MUD-SHED RAMP (tmiller 2026-07-24): the lip's INNER wall ramps up at 45deg from the
# flush skin to the lip inner-top instead of standing as a vertical step, so mud sheds up and over it
# rather than packing against a wall. run == rise == LAP_PROUD (45deg), which also fits the ~0.4mm
# flush-skin gap where the MENU/ESC bumps crowd the lip. INBOARD ONLY: an outboard ramp would put a
# re-entrant on the cavity's OUTER wall so the top mould could not pull straight up (would force a
# split cavity) -- inboard drafts the right way. Built by DRAFTING the inner hole: full size at the
# lip top, LAP_PROUD narrower each side at the flush base -> the remaining lip inner wall IS the ramp.
_iw, _il, _ir = plug_w - 0.6, plug_l - 0.6, max(plug_r - 0.3, 0.3)               # lip inner (top) footprint
lap_i = loft([Pos(KC_X, KC_Y, Z_FLUSH - EPS) * RectangleRounded(_iw - 2*KP.LAP_PROUD, _il - 2*KP.LAP_PROUD, max(_ir - KP.LAP_PROUD, 0.3)),
              Pos(KC_X, KC_Y, Z_FLUSH + KP.LAP_PROUD + EPS) * RectangleRounded(_iw, _il, _ir)])
lap   = lap_o - lap_i                                                            # ring; inner wall = clean 45deg ramp
body = flange + plug + lap
# SEAM OUTBOARD FILL (tmiller 2026-07-24): the keypad's OUTBOARD face is now ONE straight steep diagonal
# from the seam bottom (local 29.4, 2.75) up to the mud-lap outer-top (30.1, 3.6). It fills the wedge the
# case's window-rim chamfer opens, so keypad + case MATE along one mitered seam that sheds mud + prints
# support-free. Flare the plug's outboard-top out to the mud-lap outer (LAP_W) over the top 0.85 mm; RING
# only (inner prism removed) so the button field / skin membrane is untouched.
_fz0, _fz1 = Z_FLUSH - KP.SEAM_D, Z_FLUSH                                              # 2.75 .. 3.5 (local): diagonal meets the mud-lap outer-bottom, top chamfer carries it up
fill = loft([Pos(KC_X, KC_Y, _fz0) * RectangleRounded(plug_w, plug_l, plug_r),
             Pos(KC_X, KC_Y, _fz1) * RectangleRounded(KP.LAP_W, KP.LAP_L, KP.LAP_R)])
fill = fill - rrect(plug_w, plug_l, plug_r, _fz0 - EPS, _fz1 + EPS)               # keep only the outboard flare ring
body = body + fill

# hollow the shared button cavity: leaves skin (Z_SKIN_BOT..Z_FLUSH) + riser wall + flange ring
cav_w, cav_l = plug_w - 2 * WALL_T, plug_l - 2 * WALL_T
cav_r = 2.0                                                                      # internal corner radius
body = body - rrect(cav_w, cav_l, cav_r, Z_FLBOT - 1.0, Z_SKIN_BOT)

# ===========================================================================
# 2) PERIMETER SEAL BEAD — half-round on the flange TOP, poking UP into the gland.
#    Centreline = KP gland rect (GL_W x GL_L R GL_R), shared with the case gland
#    BY CONSTRUCTION. Swept D-section (Ø BEAD_W scaled to height BEAD_H).
# ===========================================================================
_wire = RectangleRounded(KP.GL_W, KP.GL_L, KP.GL_R).faces()[0].outer_wire()
_prof = Plane(origin=_wire @ 0, z_dir=_wire % 0) * Circle(KP.BEAD_W / 2.0)
_ring = scale(sweep(_prof, path=_wire), by=(1, 1, KP.BEAD_H / (KP.BEAD_W / 2.0)))  # D-section, centred Z0
body = body + Pos(KC_X, KC_Y, Z_SEAL) * _ring        # equator at flange top; lower half merges, upper pokes up

# ===========================================================================
# 3) PER-BUTTON solid drafted PLUNGER.
#    proud bump + a SOLID drafted body, widest at the skin and narrowing to the
#    contact-radius tip.  No voids at all: positive draft everywhere, so the actuator
#    draws straight off the mould core and nothing has to be cast around.
#    Contact = the bottom of the plunger (shot-1 conductive); body = shot-2.
# ===========================================================================
JUNCTION_BEVEL = 0.5   # 45° bevel at each plunger->skin junction (kills the sharp concave corner)
for (name, lx, ly, is_shot) in KP.BUTTONS:
    dia   = KP.bump_dia(is_shot)
    proud = KP.bump_proud(is_shot)
    cr    = KP.contact_r(is_shot)          # central-pillar radius == conductive contact-face radius
    R_top = KP.plunger_r_top(is_shot)                 # plunger top radius, just inside the bump base

    # outer bump, proud of the flush skin (unchanged)
    body = body + cap(lx, ly, dia, proud, Z_FLUSH)

    # solid drafted plunger: Ø(2*cr) contact tip at the bottom widening to R_top under the skin
    body = body + cone(lx, ly, Z_CONTACT, Z_SKIN_BOT + EPS, cr, R_top)

    # bevel THIS plunger's skin junction (no sharp concave corner -> prints support-free and
    # the silicone releases off the angle). Pick the skin-plane circle nearest this button, r~R_top.
    _je = sorted(body.edges().filter_by(GeomType.CIRCLE).filter_by(
        lambda e: abs(e.arc_center.Z - Z_SKIN_BOT) < 0.02
        and abs(e.arc_center.X - lx) < 0.6 and abs(e.arc_center.Y - ly) < 0.6),
        key=lambda e: abs(e.radius - R_top))
    assert _je and abs(_je[0].radius - R_top) < 0.4, "%s: plunger->skin junction edge not found" % name
    body = chamfer([_je[0]], JUNCTION_BEVEL)

# ===========================================================================
# 3b) SUPPORT WEB — fills the cavity between the plungers, skin underside down onto the PCB top.
#     The skin used to span the bare button cavity, so a press dished the whole panel rather
#     than moving one button. The web breaks that span. It works in COMPRESSION and is not part of
#     the spring; each plunger keeps KP.WEB_CLR of clear air all the way round.
# ===========================================================================
# rev 15: the web fills the WHOLE button cavity above the flange and, below it, the full PCB width out
# to the cavity ends (KP.web_land) -- it lands on the PCB and, past both PCB ends, on the retainer's
# end ledges. No clipping, so no pocket breaks out and no bare strip is left at either end.
_lx0, _lx1, _ly0, _ly1 = KP.web_land()
web = (rrect(cav_w, cav_l, cav_r, Z_FLBOT, Z_SKIN_BOT)
       + rrect(_lx1 - _lx0, _ly1 - _ly0, cav_r, Z_FINGERS, Z_FLBOT + EPS, cx=(_lx0 + _lx1) / 2, cy=(_ly0 + _ly1) / 2))
_wbb = web.bounding_box()
assert _wbb.min.X >= KC_X - KP.PCB_W/2 - 1e-6 and _wbb.max.X <= KC_X + KP.PCB_W/2 + 1e-6, (
    "support web overhangs the contact PCB sideways: X[%.2f,%.2f]" % (_wbb.min.X, _wbb.max.X))
for (name, lx, ly, is_shot) in KP.BUTTONS:
    web = web - cyl(lx, ly, Z_FINGERS - EPS, Z_SKIN_BOT + EPS,
                    KP.plunger_r_top(is_shot) + KP.WEB_CLR)

# VENT NOTCHES — cut into the web's PCB-contacting BOTTOM face only (KP.WEB_VENT_H tall). Without
# them each button is a sealed pocket: skin above, web around, PCB below, and the press works
# against trapped air instead of the skin.
# Routed along the CHAIN of button centres (the documented front->rear zig-zag), which connects all
# five pockets by construction, plus one run out to the cavity edge so they equalise with the
# perimeter. Guessed 45-degree diagonals were tried first and left 4 isolated groups: the channels
# between these buttons run at ~30/90/114/150 degrees, so diagonal rays dead-ended into the web.
def _vent(ax, ay, bx, by):
    import math
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    ang = math.degrees(math.atan2(dy, dx))
    return (Pos((ax + bx) / 2, (ay + by) / 2, Z_FINGERS + KP.WEB_VENT_H / 2)
            * Rotation(0, 0, ang) * Box(L, KP.WEB_VENT_W, KP.WEB_VENT_H))

_chain = [(KP.BUTTONS[i][1], KP.BUTTONS[i][2], KP.BUTTONS[i + 1][1], KP.BUTTONS[i + 1][2])
          for i in range(len(KP.BUTTONS) - 1)]
_cx0, _cx1, _cy0, _cy1 = KP.button_cavity()
_s = KP.BUTTONS[0]
_chain.append((_s[1], _s[2], _s[1], _cy0 - 0.5))        # SHOT out to the front cavity edge
for (ax, ay, bx, by) in _chain:
    web = web - _vent(ax, ay, bx, by)

assert web.volume > 100.0, "support web came out empty/degenerate (%.2f mm3)" % web.volume
# FLANGE GUSSET (rev 15) — a 45deg fillet of silicone where the web's outer face meets the flange underside,
# all the way round: stiffens the seal flange where it joins the web. The bracket ring is chamfered to match.
_G = KP.FLANGE_GUSSET
_gus = loft([Pos((_lx0 + _lx1) / 2, (_ly0 + _ly1) / 2, Z_FLBOT - _G) * RectangleRounded(_lx1 - _lx0, _ly1 - _ly0, cav_r),
             Pos((_lx0 + _lx1) / 2, (_ly0 + _ly1) / 2, Z_FLBOT + EPS) * RectangleRounded(_lx1 - _lx0 + 2 * _G, _ly1 - _ly0 + 2 * _G, cav_r + _G)])
_gus = _gus - rrect(_lx1 - _lx0 - 2 * EPS, _ly1 - _ly0 - 2 * EPS, cav_r, Z_FLBOT - _G - EPS, Z_FLBOT + 2 * EPS,
                    cx=(_lx0 + _lx1) / 2, cy=(_ly0 + _ly1) / 2)          # a RING outside the web, never over the pockets

# GATE — every pocket must breathe. Flood the vent layer: the air must be ONE connected region.
# A sealed pocket is invisible in a render and only shows up as a button that will not come back.
# Probe footprint must MATCH the web's rounded outline, inset 0.1: a square probe against the
# R2.0 corners leaves 4 corner slivers that count as isolated regions and fake a failure.
_air = (Pos(KC_X, KC_Y, Z_FINGERS + KP.WEB_VENT_H / 2)
        * extrude(RectangleRounded(cav_w - 0.2, cav_l - 0.2, cav_r), KP.WEB_VENT_H * 0.6)) - web
_air = _air + (Pos(KC_X, _ly0 - 0.3, Z_FINGERS + KP.WEB_VENT_H / 2) * Box(KP.WEB_VENT_W, 1.0, KP.WEB_VENT_H * 0.6, align=(C, C, Align.MIN)))
assert len(_air.solids()) == 1, (
    "support web traps air: %d isolated pocket groups at the vent layer -- every button pocket must "
    "connect to its neighbours or it presses against trapped air" % len(_air.solids()))
body = body + web + _gus
print("web: %.1f mm^3, thinnest wall %.3f mm (floor %.2f)"
      % (web.volume, KP.min_web_wall(), KP.WEB_T_MIN))

# ===========================================================================
# 4) DEBOSSED BUTTON SYMBOLS (molded relief, ~0.5 mm recessed into each bump top).
#    SHOT laser-burst · UP/DOWN arrows · MENU return · ESC cross.  The cut FOLLOWS the
#    spherical cap: (glyph prism) - (cap sphere eroded SYM_DEPTH inward) = a uniform-depth
#    recess, not a flat dimple.  No ink to wear off; FDM-mould-safe (>=0.6 mm lines).
# ===========================================================================
SYM_DEPTH, SYM_W = 0.5, 0.9
CORNER_R   = 0.3   # fillet on EVERY glyph vertex. 0.2 vs 0.3 was compared side by side and is
                   # visually indistinguishable, so this is set on RELEASE, not looks: the larger
                   # radius peels out of silicone more easily. Primary reason (tmiller 2026-07-21): sharp
                   # corners make the cast hard to pull — each one is a stress riser the silicone
                   # has to peel off, and where a tear starts. Secondary: bare triangle points
                   # were also chipping where they met the eroded cap sphere.

def _round_all(sk, r=CORNER_R):
    """Fillet every vertex of a composed glyph. Steps the radius down if a corner is too tight to
    take the full one (narrow bars, tangential bar-meets-circle joins), rather than failing."""
    for rr in (r, r * 0.6, r * 0.35):
        try:
            return fillet(sk.vertices(), radius=rr)
        except Exception:
            continue
    return sk                                             # un-filletable: keep the sharp original
VENT_CLEAR = 0.8   # keep-out RADIUS at each glyph centre. The mould's crown air-bleed vent (Ø0.8)
                   # MUST break through at the bump APEX because that is the cavity's high point —
                   # and the apex is exactly the glyph centre. So every glyph leaves this disc
                   # empty and the vent lands in a deliberate gap instead of through a stroke.
                   # Enforced by the assert under _SYMS; ESC already satisfied it by construction.

def _sym_laserburst():
    s = None                                              # NO centre dot — the vent owns the centre
    for k in range(8):
        rout = 3.5 if k % 2 == 0 else 2.4                 # 4 long + 4 short spokes = sparkle/burst
        rin  = 1.15                                       # spokes start off-centre -> Ø2.3 open centre
        spoke = Rotation(0, 0, k * 45) * (Pos(0, (rin + rout) / 2) * Rectangle(SYM_W, rout - rin))
        s = spoke if s is None else s + spoke
    return _round_all(s)

def _sym_arrow(size=3.4, up=True, stroke=0.7):
    """OUTLINE arrowhead (a triangular ring), not a solid triangle — a solid one covers the vent
    centre, and punching a Ø1.6 hole through a 2.7 triangle would leave it looking broken.
    Equilateral inradius = circumradius/2, so an inward offset of `stroke` costs 2*stroke of
    circumradius; inner inradius here = (size-2*stroke)/2 = 1.0 > VENT_CLEAR."""
    rot = 90 if up else 270
    ring = RegularPolygon(size, 3, rotation=rot) - RegularPolygon(size - 2*stroke, 3, rotation=rot)
    return _round_all(ring)

def _sym_cross(L=5.2):
    x = Rotation(0, 0, 45) * Rectangle(L, SYM_W) + Rotation(0, 0, -45) * Rectangle(L, SYM_W)
    return _round_all(x - Circle(VENT_CLEAR))             # open the crossing so the vent has a gap

def _sym_return():
    # shaft + head dropped -1.15 -> -1.40 so the shaft's top edge clears VENT_CLEAR (it used to
    # clip the keep-out disc by 0.05 mm²); the riser is lengthened to meet it. The riser sits at
    # x>=1.55 and the head's inner edge at x<=-1.85, so neither ever enters the centre disc.
    riser = Pos(2.0, 0.225) * Rectangle(SYM_W, 4.15)                  # vertical drop on the RIGHT
    shaft = Pos(-0.2, -1.40) * Rectangle(4.5, SYM_W)                  # horizontal shaft to the LEFT
    head  = Pos(-2.6, -1.40) * RegularPolygon(1.5, 3, rotation=180)   # left-pointing arrowhead
    return _round_all(riser + shaft + head)               # incl. the L-bend, not just the head

# symbols SWAPPED per tmiller 2026-07-14: UP<->DOWN arrows and MENU(return)<->ESC(cross)
_SYMS = {"SHOT": _sym_laserburst, "UP": lambda: _sym_arrow(up=False),
         "DOWN": lambda: _sym_arrow(up=True), "MENU": _sym_cross, "ESC": _sym_return}

# GATES on every glyph (both found 2026-07-21):
#  1. it may not cover the crown-vent centre, or the mould's apex vent punches through a stroke
#     and the cast symbol reads as damaged;
#  2. it must actually have rounded corners — _round_all falls back to the sharp original if the
#     fillet fails, and sharp corners make the cast hard to pull.
_GLYPH_EDGES = {}
for _n, _f in _SYMS.items():
    _g = _f()
    _hit = _g & Circle(VENT_CLEAR)
    _a = 0.0 if _hit is None else _hit.area
    assert _a < 1e-6, "glyph %s covers the vent centre: %.4f mm² inside Ø%.1f" % (_n, _a, 2*VENT_CLEAR)
    _arcs = sum(1 for e in _g.edges() if "CIRCLE" in str(e.geom_type).upper())
    _lines = sum(1 for e in _g.edges() if "LINE" in str(e.geom_type).upper())
    _GLYPH_EDGES[_n] = (_arcs, _lines)
    assert _arcs > 0, "glyph %s has NO rounded corners (fillet fell through) — cast will be hard to pull" % _n

def _deboss(sym2d, lx, ly, dia, proud, depth=SYM_DEPTH):
    r = dia / 2.0
    R = (r * r + proud * proud) / (2 * proud)            # cap sphere radius
    cz = Z_FLUSH + proud - R                             # cap sphere centre (local Z)
    apex = Z_FLUSH + proud
    prism = Pos(lx, ly, apex + 1.0) * extrude(sym2d, amount=-(proud + 2.5))   # glyph column through the cap top
    inner = Pos(lx, ly, cz) * Sphere(R - depth)          # cap eroded `depth` inward
    return prism - inner                                 # -> the top `depth` shell, glyph-shaped, curvature-following

for (name, lx, ly, is_shot) in KP.BUTTONS:
    body = body - _deboss(_SYMS[name](), lx, ly, KP.bump_dia(is_shot), KP.bump_proud(is_shot))

# ===========================================================================
# VALIDATE / REPORT
# ===========================================================================
bb = body.bounding_box()
shells = sum(len(s.shells()) for s in body.solids())
_iv = body.is_valid
print("sealed overlay — validate")
print("  glyphs  :", "  ".join("%s %d arc/%d line" % (n, a, l) for n, (a, l) in _GLYPH_EDGES.items()))
print("  valid   :", _iv() if callable(_iv) else _iv)
print("  solids  :", len(body.solids()), " shells:", shells, "(1 => no trapped void)")
print("  volume  : %.1f mm^3" % body.volume)
print("  bbox X  : [%.2f, %.2f]" % (bb.min.X, bb.max.X))
print("  bbox Y  : [%.2f, %.2f]" % (bb.min.Y, bb.max.Y))
print("  bbox Z  : [%.2f, %.2f]  (contact rest %.1f .. SHOT bump top %.1f)"
      % (bb.min.Z, bb.max.Z, Z_CONTACT, Z_FLUSH + KP.bump_proud(True)))

# ===========================================================================
# EXPORT — local-frame STEP + STL (same paths/names the rev4 model used)
# ===========================================================================
export_step(body, os.path.join(OUT, "cid_keypad_b123d.step"))
print("wrote cid_keypad_b123d.step ->", OUT)

# ===========================================================================
# 1:1 SECTION SVG — Y-Z plane through the UP/DOWN nav column (local X = 11.0),
# showing skin / bump / skirt / pip / contact (+ a PCB reference for the stroke gap)
# ===========================================================================
X_CUT = KP.BUTTONS[1][1]                                    # UP local x (== DOWN local x) = 11.0
slab  = Pos(X_CUT, KC_Y, (Z_FINGERS + Z_FLUSH) / 2) * Box(0.2, 70.0, 16.0)
cut   = Plane(origin=(X_CUT, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))

# PCB reference solid (local frame; top at the fingers plane) — for the section only
pcb_ref = Pos(KC_X, KC_Y, (Z_FINGERS - KP.PCB_T + Z_FINGERS) / 2) * Box(KP.PCB_W, KP.PCB_L, KP.PCB_T)

exp = ExportSVG(unit=Unit.MM, scale=1, line_weight=0.25, margin=2)
exp.add_layer("pcb",     fill_color=Color(0.13, 0.50, 0.20, 0.90), line_color=Color(0, 0, 0))
exp.add_layer("overlay", fill_color=Color(0.92, 0.55, 0.13, 0.90), line_color=Color(0, 0, 0))

def section_into(part, layer):
    sec = part & slab
    if sec.volume <= 1e-6:
        return
    near = sec.faces().filter_by(Axis.X).group_by(Axis.X)[0]     # keep one cut face
    for f in near:
        lf = cut.to_local_coords(f)
        lf = lf.translate((0, 0, -lf.bounding_box().min.Z))       # flatten onto the SVG plane
        exp.add_shape(lf, layer=layer)

section_into(pcb_ref, "pcb")
section_into(body,    "overlay")
exp.write(os.path.join(OUT, "cid_keypad_section.svg"))
print("wrote cid_keypad_section.svg (1:1 Y-Z section @ local X=%.1f, DOWN/UP column)" % X_CUT)
