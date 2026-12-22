"""
CID keypad — SINGLE SOURCE OF TRUTH for all keypad geometry.  (rev 11: sealed overlay, solid plunger)

This module is PURE PYTHON (no deps) so every consumer can import it cheaply:
  - keypad/models/gen_keypad_b123d.py   (the silicone OVERLAY part)
  - keypad/mold/gen_mold_b123d.py       (the 2-part casting mould)
  - keypad/board/gen_contact_pcb.py     (PCB pad centres == button centres BY CONSTRUCTION)
  - case/parametric/cid_params.py       (derives the case-frame KEY_* from here)
  - keypad/design-spec.md               (its dimension tables are emitted by `__main__` below)

WHY THIS EXISTS: the button geometry used to be hand-duplicated in 4 places with design-spec.md a
markdown "source" that nothing imported. The case drifted +7 mm (offset was mis-stated (4,55) when the
real case is (4,62)) and the silicone seal bead ended up on the OPPOSITE face from its gland — and the
fit-check never caught it (no seal-interface term). One imported module makes those bugs impossible.

To keep the frames unambiguous, all Z values are CASE-FRAME absolutes (mm). XY button centres are
given in the keypad LOCAL frame (origin at the keypad-area corner) + the single OFFSET; case-frame XY
= local + OFFSET.  case_z(local_z) = local_z + OFFSET_Z  (local Z has apron-bottom = 0).

  run:  C:/Users/tmiller/b123dv/Scripts/python.exe keypad/keypad_params.py   # prints the canonical table

Architecture (sealed overlay — buttons do NOT pierce the waterproof face):
  ONE continuous silicone skin (outer face = the sealed device surface) with proud button BUMPS;
  inside, per-button SOLID drafted plungers whose conductive tips short the contact PCB;
  the whole part sealed by ONE perimeter BEAD (on the flange TOP) pressed UP into ONE case GLAND.
  The retainer clamps the overlay perimeter AND seats the PCB -> ONE datum for seal + button stroke.
"""

# ---------------------------------------------------------------------------
# FRAME + OFFSET   (case-frame XY = local + (OFFSET_X, OFFSET_Y); case Z = local Z + OFFSET_Z)
# ---------------------------------------------------------------------------
OFFSET_X, OFFSET_Y, OFFSET_Z = 4.0, 72.8, 26.5     # OFFSET_Y 66->72.8 (case rev V 2026-11-24: keypad +6.8 toward the rear, behind the 58-long 2.0" display). KC_Y stays 23.5 since KEY_CY moved +6.8 too, so the local overlay/mould geometry is UNCHANGED.
KEY_CX, KEY_CY = 21.0, 96.3                         # keypad datum in the CASE frame (window/gland/overlay centre); 89.5->96.3 (+6.8 with OFFSET_Y)

def to_case(lx, ly):
    """keypad local XY -> case-frame XY."""
    return (lx + OFFSET_X, ly + OFFSET_Y)

def case_z(local_z):
    """keypad local Z (apron bottom = 0) -> case-frame Z."""
    return local_z + OFFSET_Z

# ---------------------------------------------------------------------------
# BUTTONS   (local-frame centres; case-frame = local + offset)
#   name, local x, local y, is_shot
# ---------------------------------------------------------------------------
BUTTONS = [
    ("SHOT", 17.0,  7.15, True),
    ("UP",   11.0, 20.45, False),
    ("MENU", 23.0, 27.25, False),
    ("DOWN", 11.0, 34.05, False),
    ("ESC",  23.0, 40.85, False),
]   # rev6 zig-zag: SHOT centred at the FRONT (low case-Y), nav ascending toward the rear;
    # left col UP/DOWN (x11), right col MENU/ESC (x23).  front->rear: SHOT UP MENU DOWN ESC.

def buttons_case():
    """[(name, case_x, case_y, is_shot), ...]"""
    return [(n, lx + OFFSET_X, ly + OFFSET_Y, s) for (n, lx, ly, s) in BUTTONS]

# ---------------------------------------------------------------------------
# Z-STACK   (CASE-FRAME absolutes, mm)   — reused UNCHANGED from rev4; the electrical stack is identical
# ---------------------------------------------------------------------------
PANEL_OUTER = 30.0     # top-panel outer / flush face
PANEL_INNER = 27.5     # top-panel inner face = overlay flange TOP = seal plane
FLANGE_BOT  = 25.5     # overlay flange bottom = retainer clamp plane (rev15: flange 1.0 -> 2.0 thick, grown down, to stiffen the seal)
CONTACT_REST = 24.9    # conductive pip tip at REST
FINGERS     = 23.5     # contact-PCB top / ENIG fingers (pip lands here)
STROKE      = CONTACT_REST - FINGERS    # 1.4 mm

# ---------------------------------------------------------------------------
# OVERLAY — outer skin + button bumps
# ---------------------------------------------------------------------------
OV_W, OV_L, OV_R = 35.0, 58.0, 4.0          # overlay flange / footprint (rev15 +1/side +1/end, tmiller 2026-09-23: the skin pulled in from the sides; case X3.5..38.5 clears the insert bosses by 0.1)
BUMP_PROUD_SHOT, BUMP_PROUD_NAV = 2.0, 1.5  # bump height proud of the flush face (tmiller: 2.0 SHOT)
BUMP_DIA_SHOT,  BUMP_DIA_NAV    = 14.0, 12.0 # bump base Ø (spherical cap; rev6: bigger for gloves)

def bump_proud(is_shot): return BUMP_PROUD_SHOT if is_shot else BUMP_PROUD_NAV
def bump_dia(is_shot):   return BUMP_DIA_SHOT  if is_shot else BUMP_DIA_NAV

# GLOVE + PRINT gate: adjacent bump BASES must never merge (cast bumps stay distinct and the FDM
# cavity web between them still slices).  Self-checked at import, so EVERY consumer validates it.
def min_bump_gap():
    """Smallest bump-base edge-to-edge gap (mm): min over pairs of (centre distance - r_i - r_j)."""
    b = [(lx, ly, bump_dia(s) / 2.0) for (_, lx, ly, s) in BUTTONS]
    return min(((bx - cx) ** 2 + (by - cy) ** 2) ** 0.5 - rb - rc
               for i, (bx, by, rb) in enumerate(b) for (cx, cy, rc) in b[i + 1:])

MIN_BUMP_GAP = 1.5   # mm floor (tmiller FDM / glove); rev6 zig-zag min is ~1.59 (SHOT <-> UP)
assert min_bump_gap() >= MIN_BUMP_GAP - 1e-9, \
    "bump bases too close: min gap %.3f mm < %.1f mm floor" % (min_bump_gap(), MIN_BUMP_GAP)

# ---------------------------------------------------------------------------
# INSIDE ACTUATOR — per-button SOLID drafted plunger + conductive contact face
# ---------------------------------------------------------------------------
SKIN_T          = 2.0    # continuous outer-skin membrane thickness, grown INWARD off the flush face
PLUNGER_R_INSET = 2.6    # plunger top radius, inset from the bump base radius. 0.6 -> 2.6 (tmiller
                         # 2026-08-21: "if we make the cone base smaller it will reduce the force
                         # needed"). The BUMP diameters do not move -- they are the glove targets.
                         # Shrinking the hidden cone while the web pocket stays put converts the
                         # freed 2.0 mm/side into spring annulus: WEB_CLR 1.0 -> 3.0 keeps the
                         # pocket radius (R_top + WEB_CLR) exactly where it was, so the web, its
                         # 0.791 mm walls and the mould core are all unchanged.

# The conductive face is the SAME SIZE as the PCB pad it lands on (tmiller 2026-08-14), so it is
# DERIVED from FIELD_D_* in the CONTACT PCB section below rather than carrying its own number —
# resize the field and the silicone face follows. (Only called by consumers after import, so the
# forward reference to field_d() resolves.)
def contact_r(is_shot):     return field_d(is_shot) / 2.0
def plunger_r_top(is_shot): return bump_dia(is_shot) / 2.0 - PLUNGER_R_INSET

# ---------------------------------------------------------------------------
# SUPPORT WEB  (rev 13, tmiller 2026-08-21: "extend walls around each button down to the pcb")
#   The skin spanned the bare 24.6 x 47.6 button cavity with nothing under it, so a press dished
#   the whole panel instead of moving one button -- that is BOTH the mushy feel and the centre sag.
#   The web fills the cavity between the plungers from the skin underside down onto the PCB top,
#   breaking that span. It is a SUPPORT IN COMPRESSION, not part of the spring.
# ---------------------------------------------------------------------------
WEB_CLR    = 3.0    # gap from every plunger edge = the SPRING ANNULUS. DO NOT TRIM THIS TO BUY
                    # WEB WALL -- 2.9 was tried and it put all four nav pockets EXACTLY TANGENT to
                    # the riser wall (0.000 mm), which preprint_check caught as "bore<->bore 0.000".
                    # A tangent cut is a zero-thickness knife edge; the 0.009 mm of slot width it
                    # bought is worth far less than the sliver it made. The deadlock, so nobody
                    # re-derives it:  clean overrun needs r_nav + WEB_CLR >= 6.400
                    #                 a 0.80 mm web wall needs r_nav + WEB_CLR <= 6.395
                    # infeasible by 0.005 mm, and the buttons CANNOT move -- buttons_case() drives
                    # the frozen contact-PCB pad centres. Tracks PLUNGER_R_INSET
                    # so the pocket radius stays fixed; see PLUNGER_R_INSET.
                    # was 1.0. Sized so the widest pocket (UP/DOWN, 0.9 mm from
                    # the riser wall) OVERRUNS the cavity edge by 0.1 instead of landing tangent to
                    # it -- a tangent cut leaves a zero-thickness sliver the boolean cannot resolve.
WEB_T_MIN  = 0.78   # floor on the surviving wall. A web wall is a SLOT in the printed core, so the
                    # natural floor would be preprint_check's MIN_GAP 0.80 -- but 0.791 is the most
                    # this button pitch allows without a tangent sliver (see WEB_CLR), so the guard
                    # sits just under it to catch regression, not to enforce the heuristic.
                    # Binding channel is SHOT<->UP (plunger edges 2.79
                    # apart), which leaves 2.79 - 2*WEB_CLR = 0.79 mm.
WEB_VENT_W = 2.0    # vent notch width
WEB_RING_MIN = 0.8  # rev 15 (tmiller 2026-09-23): every button's web RING must be closed. The rev-14
                    # web was clipped 1 mm inside the contact PCB and 0.1 inside the cavity, so the
                    # pockets broke out through its edge and left bare strips at both ends; the skin
                    # deformed there, pulled the side seal and made every button feel different.
                    # Now the web fills the whole button cavity above the flange and, below it, the
                    # full PCB width out to the cavity ends (landing on the PCB + the retainer's end
                    # ledges), and every pocket keeps at least this much silicone round it.
WEB_VENT_H = 0.5    # vent notch height, cut into the PCB-contacting BOTTOM face only, so every
                    # pocket breathes into its neighbours. Without it each button is a sealed air
                    # pocket (skin above, web around, PCB below) and presses against trapped air.

def min_web_wall():
    """Thinnest surviving web wall between any two button pockets (mm)."""
    b = [(lx, ly, plunger_r_top(s)) for (_n, lx, ly, s) in BUTTONS]
    return min(((bx - cx) ** 2 + (by - cy) ** 2) ** 0.5 - rb - rc - 2 * WEB_CLR
               for i, (bx, by, rb) in enumerate(b) for (cx, cy, rc) in b[i + 1:])

assert min_web_wall() >= WEB_T_MIN - 1e-9, (
    "support web pinches out: thinnest wall %.3f mm < %.2f floor -- reduce WEB_CLR or move buttons"
    % (min_web_wall(), WEB_T_MIN))

def local_z(case_z):
    """CASE-frame Z -> keypad LOCAL Z (inverse of case_z())."""
    return case_z - OFFSET_Z

# ---------------------------------------------------------------------------
# SEAL — ONE perimeter bead (on the flange TOP) -> ONE case gland.  Centreline shared BY CONSTRUCTION.
# ---------------------------------------------------------------------------
WIN_W, WIN_L, WIN_R = 30.0, 53.0, 3.0       # keypad WINDOW opening through the panel (rev12 28x51; rev15 +1/side +1/end)
# rev12 WIDENING — why 28 and not more. The button cavity is WIN_W - 2*FIT_CLR - 2*WALL_T,
# so at 25 it spanned local X 6.2..27.8 while a nav plunger (x11/x23, r5.4) spans 5.6..16.4:
# each nav plunger was buried 0.6 mm INTO the riser wall, bonding its skirt to the wall on the
# outboard side only = an asymmetric spring that SHOT (centred) does not have. At 28 the wall
# inner face moved to 4.70 and every plunger cleared it by 0.9 mm; rev 15 (30 wide) adds 1 mm more.
LAP_OFF, LAP_PROUD  = 1.4, 0.4              # (rev15 0.6 -> 1.4 with SEAM_D: more silicone at the window edge) MUD-LAP rim: LAP_OFF sizes the outer ~47deg seam diagonal that mitres into the case window-rim chamfer; LAP_PROUD = rim proud height + the inner 45deg mud-shed ramp run. Sheds mud/debris -- NOT a seal (the inboard bead/gland is the seal).
SEAM_D = 1.6                                # depth of the window-edge seam diagonal; its width is LAP_OFF + FIT_CLR = 1.5 (47deg: steeper than 45 so the lid prints it unsupported)
FLANGE_GUSSET = 1.0                         # 45deg silicone gusset where the web's outer face meets the flange underside (rev15)
GLAND_OFF, GLAND_WIDE, GLAND_DEEP = 1.8, 1.0, 0.9   # rev15: bead/gland 1.5 -> 1.8 outboard (tmiller: keeps lid between the seam chamfer and the gland)   # gland centreline offset outboard of window; groove width; depth up into panel
BEAD_W, BEAD_H = 1.0, 0.8                   # perimeter bead: width, proud height (poking UP off the flange top into the gland)

# derived seal/window rectangles (centred on KEY_CX,KEY_CY)
LAP_W, LAP_L, LAP_R = WIN_W + 2*LAP_OFF,   WIN_L + 2*LAP_OFF,   WIN_R + LAP_OFF     # proud-lap outer footprint 29.2 x 52.2 R3.6
GL_W,  GL_L,  GL_R  = WIN_W + 2*GLAND_OFF, WIN_L + 2*GLAND_OFF, WIN_R + GLAND_OFF   # gland centreline 31 x 54 R4.5

# --- window fit + riser wall (were literals in gen_keypad_b123d.py until 2026-07-25) --------
# Here so the button-cavity bounds are DERIVABLE, which is what the guard below asserts.
FIT_CLR = 0.1    # tmiller standard fit clearance per side, plug into the case window
WALL_T  = 1.6    # window-perimeter riser-wall thickness (skin down to flange)

KC_X, KC_Y = KEY_CX - OFFSET_X, KEY_CY - OFFSET_Y      # keypad datum in the LOCAL frame

def button_cavity():
    """(x0, x1, y0, y1) of the hollow button cavity, LOCAL frame.

    The plungers hang in this volume; its edge IS the riser wall's inner face.
    """
    w = WIN_W - 2 * FIT_CLR - 2 * WALL_T
    l = WIN_L - 2 * FIT_CLR - 2 * WALL_T
    return KC_X - w / 2, KC_X + w / 2, KC_Y - l / 2, KC_Y + l / 2

# GUARD — a plunger that reaches the riser wall FUSES to it, bonding its skirt on ONE side only.
# That is an asymmetric spring: the button collapses crookedly and feels stiffer than its
# neighbours, and it is invisible in a render. It shipped TWICE — on X (all four nav buttons,
# through rev 11) and then on Y (SHOT front + ESC rear), the second surviving because the rev-12
# fix checked the X axis ONLY and reported "fusion cured". tmiller caught it by reading the
# underside render. Hence: assert EVERY button on EVERY axis, at import, for every consumer.
MIN_PLUNGER_WALL_GAP = 0.8

def min_plunger_wall_gap():
    """Smallest plunger-edge-to-cavity-wall gap over every button and BOTH axes (mm)."""
    x0, x1, y0, y1 = button_cavity()
    worst = None
    for (_n, lx, ly, s) in BUTTONS:
        r = plunger_r_top(s)
        for g in ((lx - r) - x0, x1 - (lx + r), (ly - r) - y0, y1 - (ly + r)):
            worst = g if worst is None else min(worst, g)
    return worst

assert min_plunger_wall_gap() >= MIN_PLUNGER_WALL_GAP - 1e-9, (
    "plunger fuses into the riser wall: min gap %.3f mm < %.1f mm floor — widen WIN_W/WIN_L "
    "(and OV_W/OV_L with them)" % (min_plunger_wall_gap(), MIN_PLUNGER_WALL_GAP))


# ---------------------------------------------------------------------------
# CONTACT PCB (case frame) — reused UNCHANGED; here so PCB pad centres == button centres by construction
# ---------------------------------------------------------------------------
PCB_W, PCB_L, PCB_T = 28.0, 47.0, 1.6
PCB_CR = 3.0                                # routed corner radius (board is FROZEN at R3.0 — gen_contact_pcb + verify_fits both read it here)
PCB_X0, PCB_Y0 = 7.0, 72.8                  # X0 4->7 re-centres the 28-wide PCB on KEY_CX=21 -> X7..35; Y0 66->72.8 (+6.8 keypad scoot, case rev V) -> Y72.8..119.8
PCB_HOLE_D = 2.2                            # 4x mounting holes, 2.6 from each edge
PCB_HOLES = [(PCB_X0+2.6, PCB_Y0+2.6), (PCB_X0+PCB_W-2.6, PCB_Y0+2.6),
             (PCB_X0+2.6, PCB_Y0+PCB_L-2.6), (PCB_X0+PCB_W-2.6, PCB_Y0+PCB_L-2.6)]
# interdigitated comb field per button (design-spec §4): mask window + finger/gap
FIELD_D_SHOT, FIELD_D_NAV = 6.5, 5.5        # exposed field; the conductive face is cast to MATCH it
FINGER = GAP = 0.4                          # comb pitch 0.8; the face bridges the 0.4 BTN<->GND gap

def field_d(is_shot): return FIELD_D_SHOT if is_shot else FIELD_D_NAV

# GATE: the conductive face is the plunger's bottom, so it has to stay inside the plunger's TOP or
# the "cone" inverts into an undercut that will not draw off the mould core.
assert all(contact_r(s) < plunger_r_top(s) - 0.5 for (_n, _x, _y, s) in BUTTONS), \
    "conductive face Ø%.1f/%.1f is too close to the plunger top — the plunger stops drafting" % (
        FIELD_D_SHOT, FIELD_D_NAV)

# ---------------------------------------------------------------------------
# WEB POCKET vs WEB EDGE — last, because it reads PCB_W/PCB_L from the section above.
# ---------------------------------------------------------------------------
WEB_TANGENT_MIN = 0.05   # a pocket edge must never land this close to a web edge

def web_footprint():
    """(x0, x1, y0, y1) of the web at its NARROWEST, LOCAL frame: the button cavity (above the flange).
    Below the flange it widens to web_land()."""
    return button_cavity()

def web_land():
    """(x0, x1, y0, y1) of the web below the flange, LOCAL frame: the full contact-PCB width, and the
    cavity length -- it runs past both PCB ends onto the retainer's end ledges."""
    cx0, cx1, cy0, cy1 = button_cavity()
    return KC_X - PCB_W / 2.0, KC_X + PCB_W / 2.0, cy0, cy1

def pocket_wall_clearances():
    """Signed gap from every web pocket to each web edge (negative = the pocket overruns it)."""
    x0, x1, y0, y1 = web_footprint()
    out = []
    for (n, lx, ly, s) in BUTTONS:
        pr = plunger_r_top(s) + WEB_CLR
        out += [(n, "west", (lx - pr) - x0), (n, "east", x1 - (lx + pr)),
                (n, "south", (ly - pr) - y0), (n, "north", y1 - (ly + pr))]
    return out

# GATE — a pocket landing TANGENT to a web edge leaves a zero-thickness knife edge: a degenerate
# boolean, an unprintable core feature, and invisible in a render. It shipped once (WEB_CLR 2.9 put
# all four nav pockets at exactly 0.000). Either overrun clearly or stand clearly off; never touch.
assert all(abs(d) >= WEB_TANGENT_MIN - 1e-9 for (_n, _e, d) in pocket_wall_clearances()), (
    "web pocket lands tangent to a web edge: " + ", ".join(
        "%s %s %+.3f" % (n, e, d) for (n, e, d) in pocket_wall_clearances()
        if abs(d) < WEB_TANGENT_MIN))

# GATE (rev 15) — every ring CLOSED: no pocket may break out through the web edge.
assert all(d >= WEB_RING_MIN - 1e-9 for (_n, _e, d) in pocket_wall_clearances()), (
    "web ring open or too thin (floor %.2f): " % WEB_RING_MIN + ", ".join(
        "%s %s %+.3f" % (n, e, d) for (n, e, d) in pocket_wall_clearances() if d < WEB_RING_MIN))

# ---------------------------------------------------------------------------
if __name__ == "__main__":
    print("CID keypad — canonical dimensions (rev 11 sealed overlay, solid plunger)\n")
    print("offset (case = local +): (%.1f, %.1f, %.1f)   keypad datum (case): (%.1f, %.1f)"
          % (OFFSET_X, OFFSET_Y, OFFSET_Z, KEY_CX, KEY_CY))
    print("\nbuttons (local -> case):")
    for (n, lx, ly, s) in BUTTONS:
        cx, cy = to_case(lx, ly)
        print("  %-4s local(%5.1f,%5.1f) -> case(%5.1f,%5.1f)  %s  bump O%.1f proud %.1f  contact O%.1f"
              % (n, lx, ly, cx, cy, "SHOT" if s else "nav ", bump_dia(s), bump_proud(s), 2*contact_r(s)))
    _g = min_bump_gap()
    print("\nmin bump-base gap: %.2f mm  (floor %.1f)  -> %s"
          % (_g, MIN_BUMP_GAP, "OK" if _g >= MIN_BUMP_GAP - 1e-9 else "FAIL"))
    print("\nZ-stack (case): outer %.1f  inner/flange-top %.1f  flange-bot %.1f  contact-rest %.1f  fingers %.1f  stroke %.1f"
          % (PANEL_OUTER, PANEL_INNER, FLANGE_BOT, CONTACT_REST, FINGERS, STROKE))
    print("overlay  %.0fx%.0f R%.1f   window %.0fx%.0f R%.1f   proud-lap %.1fx%.1f R%.1f prd%.1f   gland CL %.0fx%.0f R%.1f  %.1fx%.1f   bead %.1fx%.1f"
          % (OV_W, OV_L, OV_R, WIN_W, WIN_L, WIN_R, LAP_W, LAP_L, LAP_R, LAP_PROUD,
             GL_W, GL_L, GL_R, GLAND_WIDE, GLAND_DEEP, BEAD_W, BEAD_H))
    print("PCB %.0fx%.0fx%.1f at (%.0f,%.0f)  fields SHOT O%.1f / nav O%.1f  comb %.1f/%.1f"
          % (PCB_W, PCB_L, PCB_T, PCB_X0, PCB_Y0, FIELD_D_SHOT, FIELD_D_NAV, FINGER, GAP))
