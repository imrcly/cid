"""
CID keypad casting mold — PARAMETRIC build123d rebuild.  (rev 8: BALANCED INJECTION FEED)

The goal is a steady PRESSURISED fill that reaches all five buttons evenly — not a gravity pour.
Two things had to change for that, and only the first was obvious:

  0. rev9 — the injection port moved ONTO the ring runner: the sprue now drops straight into the
     runner instead of reaching it down a 9.1 mm trench across the parting face. Wall out to the
     block face grew 4.7 -> 9.8 mm as a side effect, so there is more meat to tap.
  1. rev7 — the gravity pour basin/funnel became a tapped port in the cavity roof, taking a
     luer-lock-socket / 1/4-28-UNF-male fitting; a luer syringe locks on and injects. The cavity
     roof grew (ROOF_TOP) so there is material to tap. The port is 1/4-28 UNF (was 1/8-27 NPT).

  2. rev8 — the single flange-edge gate rev7 inherited from the gravity design was the real
     limit. The part is ONE skin over a SHARED hollow, so silicone crawls to each button
     radially across the skin: from a +Y end gate that is 13.7 mm to ESC but 40.7 mm to
     SHOT (3.0x), so SHOT — the primary button — filled last and packed least. Pressure cannot
     fix that; flow-path length is geometry. So the flash gutter became a RING RUNNER feeding
     six PIN GATES, each at the apron point nearest its own button: worst path 9.05 mm, spread
     1.15x. The ring is deliberately ~8x less restrictive than the gates so it pressurises
     before it meters (a gutter-sized ring would dump near the port and starve the far side).

Consequences of the ring: the wall grew 11->16 mm (MW) to carry ring + pegs + clamps; the flow
fronts now converge on the skin centreline, which owns no button, so EXTRA_VENTS puts two vents
in the button gaps there; and the M3 clamps gained a mid-span pair (unused at hand-syringe
pressure — they exist so a later pressure-pot upgrade needs no reprint). The gates still land
OUTSIDE the seal bead. Crown venting is unchanged — inject until every crown vent weeps.

2-part FDM casting mold, derived as the NEGATIVE of the rev5 silicone overlay part
(../models/cid_keypad_b123d.step) and split at the apron seam (PART_Z = flange top).
Every button / seal / vent dimension comes from keypad/keypad_params.py (imported as KP);
NOTHING is re-hardcoded — the rev4 crown-vent BUTTONS list is gone, positions AND heights
now derive from KP.BUTTONS + KP.bump_proud().

rev5 vs rev4 — the part changed from through-panel dome crowns to a SEALED OVERLAY, so:
  * CAVITY (top half): a broad shallow pan forming the CONTINUOUS outer skin + 5 shallow
    spherical-cap BUMPS. No tall per-crown bores/necks (those are gone). The crown air-bleed
    vents now sit at the real BUMP TOPS — local Z (PANEL_OUTER-OFFSET_Z)+bump_proud =
    5.5 SHOT / 5.0 nav (rev4 wrongly assumed a flat 4.5 crown).
  * CORE (bottom half): forms the underside — the button cavity, the drafted PLUNGER wells
    (each ending in the two-pour conductive contact-face seat, cast face-up so gravity pins
    shot-1), and the ONE perimeter bead groove. (The bead pokes UP off the flange top, above the
    parting plane, so block-minus-part lands its groove in the CAVITY by construction — the
    "correct face", fixing rev4's wrong-face bug; see VALIDATE.)
  * BLIND pip wells: rev8 had a pour vent from each well floor through the core back face to
    bleed the OLD hollow dome's air. The plunger is solid now, so there is no dome air pocket —
    and a floor vent only let shot-2 push the graphite shot-1 conductive tip out the bottom. The
    vent is DELETED; each well is a sealed cup (shot-1 stays put) and residual shot-2 air bleeds
    UP through the 5 cavity crown vents.

Kept from rev4: the 2-part split at the apron seam; conical self-registration index pegs; M3
corner clamp holes; feed gated OUTSIDE the single perimeter bead. (The rev4 flash gutter and the
gravity basin+sprue+runner are GONE — see rev8 above; the ring runner is now both feed and flash
catcher.) Two-pour cast intent preserved: shot-1 conductive into the pip wells -> B-stage ->
shot-2 body over -> clamp -> cure.

Run:  C:/Users/tmiller/b123dv/Scripts/python.exe keypad/mold/gen_mold_b123d.py
Out (keypad/mold/): mold_cavity_b123d.step, mold_core_b123d.step
"""
from build123d import *
import os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
PART = os.path.join(HERE, "..", "models", "cid_keypad_b123d.step")
OUT = HERE

# ---- SINGLE SOURCE OF TRUTH (keypad/keypad_params.py) ----------------------
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..")))
import keypad_params as KP

MW = 16.0       # mould wall around the part: 11->16 to carry the ring runner + pegs + clamps
ROOF_TOP = 10.0 # cavity roof above bump tops: 3->10, deep enough to tap the port and still leave
                # a real sprue run down to the parting plane
ROOF_BOT = 3.0  # core floor below the (now blind) pip wells
PART_Z = 1.0    # parting plane = apron top (the flange seam) = KP.PANEL_INNER - OFFSET_Z

# ---- INJECTION PORT — luer-lock socket <-> 1/4-28 UNF male fitting -------------------------
# Plain bore, tapped 1/4-28 UNF AFTER printing; FDM-printed threads don't seal.
# 1/4-28 is the stock luer-adapter thread in lab fluidics, and a TRUE 1/4 in: major dia 6.35 mm.
# (It replaces 1/8-27 NPT. NOT 1/4 NPT — that is a nominal PIPE size, 11.11 mm tap drill.)
PORT_TAP_D     = 5.4   # 1/4-28 UNF tap drill = #3 (0.2130 in / 5.41 mm)
PORT_TAP_DEPTH = 8.0   # tapped depth: the adapter's male thread is ~6.4 mm, so it bottoms on the
                       # sprue shoulder (a flat seat), not on thread runout
SPRUE_D       = 3.0    # feed from the bore bottom down to the parting plane

# ---- RING RUNNER + PIN GATES (rev 8) --------------------------------------------------------
# The part is ONE skin over a SHARED hollow, so silicone reaches every button by crawling
# radially across the skin from the window riser wall. A single end gate therefore makes
# flow length — not pressure — the limit: 13.7 mm to ESC vs 40.7 mm to SHOT (3.0x).
# A perimeter ring feeding pin gates at each button's nearest flange point cuts the worst path
# to 9.05 mm at 1.15x spread.
# SIZING RULE: the ring must be MUCH less restrictive than the gates, or the near-port gates
# dump and the far side starves. R ~ L/(w*h^3): ring 97/(4*2.5^3)=1.6 vs gate 2/(0.8*0.6^3)=11.6,
# so the ring pressurises ~8x more easily than it gates. A gutter-sized 3x1.5 ring FAILS this.
RING_W, RING_D, RING_OFF = 4.0, 2.5, 1.0   # ring width, depth below the parting plane, land inboard
GATE_W, GATE_H = 0.8, 0.6                  # pin-gate cross-section through that land
# Perimeter feed converges on the skin centreline, which no button or vent sits on — these two
# vents sit in the button gaps at the last-to-fill points so that air is not sealed in.
EXTRA_VENTS = [(17.0, 17.0), (17.0, 31.0)]
for (_vx, _vy) in EXTRA_VENTS:                 # they sit in the gaps BETWEEN bumps — keep them there
    _cl = min(((_vx-lx)**2 + (_vy-ly)**2)**0.5 - KP.bump_dia(s)/2 for (n, lx, ly, s) in KP.BUTTONS)
    assert _cl > 0.5, "last-to-fill vent (%.1f,%.1f) is only %.2f mm off a bump base" % (_vx, _vy, _cl)

# local-frame Z datums (the STEP is in the keypad LOCAL frame: local Z = case Z - OFFSET_Z)
def locz(case_z): return case_z - KP.OFFSET_Z
Z_FLUSH   = locz(KP.PANEL_OUTER)     #  3.5  flush skin / bump base
Z_CONTACT = locz(KP.CONTACT_REST)    # -1.6  pip-well floor (conductive contact-face tip)
assert abs(PART_Z - locz(KP.PANEL_INNER)) < 1e-9, "parting plane must be the flange-top seam"


def box(x0, y0, z0, x1, y1, z1):
    return Pos(x0, y0, z0) * Box(x1-x0, y1-y0, z1-z0, align=(Align.MIN, Align.MIN, Align.MIN))

def zpin(x, y, z0, z1, r):
    """Vertical cylinder spanning z0..z1 (a straight vertical channel: port bore / sprue)."""
    return Pos(x, y, (z0+z1)/2) * Cylinder(r, z1-z0)


part = import_step(PART)
bb = part.bounding_box()
bx0, by0 = bb.min.X - MW, bb.min.Y - MW
bx1, by1 = bb.max.X + MW, bb.max.Y + MW
bz0, bz1 = bb.min.Z - ROOF_BOT, bb.max.Z + ROOF_TOP
print("part bb:", [round(v, 1) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)])

# apron extents = the part's XY bounding box (the apron is the outermost feature in XY)
ax0, ay0, ax1, ay1 = bb.min.X, bb.min.Y, bb.max.X, bb.max.Y

# port centre: keeps the rev6 sprue X (off-centre on the +Y flange, clear of the mid clamp screw).
# rev9 (tmiller 2026-08-21: "if we scootch the fill port into the fill leveling ring it will fill
# smoother"): Y moves from the +Y wall ONTO the ring runner itself. It used to sit at Y60.1, 3.6 mm
# outboard of the ring, and reach it through a 3.0 x 9.1 x 2.5 mm rectangular trench cut in the core
# parting face -- two 90-degree turns and an abrupt expansion before the silicone ever saw the
# runner. Now the sprue drops STRAIGHT into the ring and splits both ways; the trench is deleted.
# DERIVED so it tracks the ring: the sprue's outboard wall sits flush with the ring's outer wall.
PORT_X = ax0 + 0.30*(ax1-ax0)
PORT_Y = ay1 + RING_OFF + RING_W - SPRUE_D/2
_ring_y0, _ring_y1 = ay1 + RING_OFF, ay1 + RING_OFF + RING_W
assert _ring_y0 <= PORT_Y - SPRUE_D/2 and PORT_Y + SPRUE_D/2 <= _ring_y1, (
    "sprue does not land inside the ring runner: sprue Y%.2f..%.2f vs ring Y%.2f..%.2f"
    % (PORT_Y-SPRUE_D/2, PORT_Y+SPRUE_D/2, _ring_y0, _ring_y1))
_bead_y1 = (KP.KEY_CY - KP.OFFSET_Y) + KP.GL_L/2      # outermost seal-bead gland centreline
assert PORT_Y - PORT_TAP_D/2 > _bead_y1 + 1.5, \
    "port bore at Y%.1f breaches the seal bead at Y%.1f" % (PORT_Y, _bead_y1)

block = box(bx0, by0, bz0, bx1, by1, bz1)
tooling = block - part           # single connected mould negative
# cavity = the TOP block's main solid (skin pan + shallow bump cups + bead groove + apron-top).
# The dome-interior fill-PINS that the parting slices off would float free in the cavity, so keep
# only the main solid and define core = tooling - cavity: that keeps each dome/pip PIN attached to
# the core through the open apron column below it (the flexible silicone is peeled off it).
cav_all = tooling & box(bx0, by0, PART_Z, bx1, by1, bz1)
cavity = max(cav_all.solids(), key=lambda s: s.volume)
# The under-skin fill (window interior, parting..skin-underside) must live on the CORE, where it
# forms the skin underside as a SUPPORTED top boss.  The naive max-solid split hands it to the
# cavity, where it is a big flat down-facing overhang that won't print.  Re-cut it onto the core:
KCX, KCY = KP.KEY_CX - KP.OFFSET_X, KP.KEY_CY - KP.OFFSET_Y
_ZSK = Z_FLUSH - KP.SKIN_T                                   # skin underside
under = cavity & box(KCX - KP.WIN_W/2 + 1.0, KCY - KP.WIN_L/2 + 1.0, PART_Z,
                     KCX + KP.WIN_W/2 - 1.0, KCY + KP.WIN_L/2 - 1.0, _ZSK)
cavity = max((cavity - under).solids(), key=lambda s: s.volume)
core = tooling - cavity

# ---- mould features (subtracted from BOTH halves so they align) ------------
cyl = lambda x, y, r: Pos(x, y, bz0-1) * Cylinder(r, (bz1-bz0)+2, align=(Align.CENTER, Align.CENTER, Align.MIN))
# registration (design-spec 3): TWO CONICAL index pegs, one on the -Y edge and one on the +Y
# edge (two pegs => rotational lock). A cone boss on the core self-seats into a matching socket
# in the cavity (no loose dowels). Pegs can only live in the perimeter frame where both halves
# meet at the parting plane (dead-centre sits over the silicone apron -> the boss floats).
# Wide + STUBBY (Ø4.9 base -> Ø2.9 tip, 2.6 tall) so the boss prints clean instead of as a thin
# spike; each peg is centred BETWEEN the ring runner's outer wall and the block edge, so both
# its walls stay equal and grow with MW. The +Y peg is also shifted to +X: the port bore now
# owns the middle of the +Y frame. M3 clamp screws are straight thru-holes in the outer wall —
# 4 at the CORNERS, plus 2 at MID-SPAN of the long edges. The mid-span pair is unused at hand-
# syringe pressure (the block only bows ~0.05 mm on the corner four); they exist so a later
# pressure-pot / cartridge-gun upgrade does not need a mould reprint.
ed = 4.5
pe = (MW - RING_OFF - RING_W) / 2          # peg inset from the block edge
clamps = [(bx0+ed, by0+ed), (bx1-ed, by0+ed),
          (bx0+ed, by1-ed), (bx1-ed, by1-ed),
          (bx0+ed, (by0+by1)/2), (bx1-ed, (by0+by1)/2)]
reg = [((bx0+bx1)/2, by0 + pe),
       (ax1 - 5.0,   by1 - pe)]
assert (reg[1][0]-PORT_X)**2 + (reg[1][1]-PORT_Y)**2 > (PORT_TAP_D/2 + 2.5 + 1.5)**2, \
    "+Y index peg fouls the injection-port bore"
for (x, y) in reg:
    core = core + Pos(x, y, PART_Z) * Cone(2.35, 1.35, 2.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cavity = cavity - Pos(x, y, PART_Z) * Cone(2.5, 1.5, 2.7, align=(Align.CENTER, Align.CENTER, Align.MIN))
for (x, y) in clamps:
    cavity = cavity - cyl(x, y, 1.7); core = core - cyl(x, y, 1.7)

# CAPTURED NUTS: a hex trap for an M3 nut under every clamp hole, open on the core's bed face, so all
# 6 clamps torque from the cavity top with one hex key and the block holds tight under syringe
# pressure. Flats face the long (+-X) edges.
NUT_AF, NUT_T = 5.5, 2.4                 # ISO 4032 M3 hex nut
TRAP_AF = NUT_AF + 2 * KP.FIT_CLR        # 5.7
BOLT_L, WASHER_T = 20.0, 0.5             # M3x20 socket head + ISO 7089 M3 washer under the head
_tip = bz1 + WASHER_T - BOLT_L           # bolt tip Z
# nut's lower face 0.5 above the nominal tip, so a bolt at the short end of its length tolerance
# (js15, +-0.42 at 20 mm) still runs through the whole nut
TRAP_D = (_tip - bz0) + 0.5 + NUT_T
for (x, y) in clamps:
    core = core - Pos(x, y, bz0 - 0.01) * extrude(
        RegularPolygon(TRAP_AF / 2, 6, major_radius=False, rotation=30), TRAP_D + 0.01)
assert _tip - bz0 >= 0.42 + 0.1, "M3x%g tip %.2f above the bed face: a long bolt would stand the mould on it" % (BOLT_L, _tip - bz0)
assert PART_Z - (bz0 + TRAP_D) >= 2.0, "nut-trap roof %.2f mm, under 2 mm" % (PART_Z - (bz0 + TRAP_D))
print(f"nut traps: 6x M3 hex AF{TRAP_AF:.1f} x {TRAP_D:.2f} deep, roof {PART_Z-(bz0+TRAP_D):.2f} | stack "
      f"{bz1-bz0:.1f}, M3x{BOLT_L:g}+washer tip {_tip-bz0:.2f} above the bed face")

# CAVITY crown air-bleed vents (design-spec 3): a TAPERED cone at each button's HIGH POINT up
# through the cavity roof — Ø0.8 at the bump top widening to Ø1.4 at the exit so trapped air
# bleeds out as the cavity closes, the FDM print stays clean, and the vent pin demoulds UP with
# the cavity. rev5: the high point is now the BUMP TOP, taken from KP -> Z_FLUSH+bump_proud =
# 5.5 SHOT / 5.0 nav (NOT rev4's flat 4.5). Positions + is_shot come from KP.BUTTONS.
for (nm, lx, ly, is_shot) in KP.BUTTONS:
    z_top = Z_FLUSH + KP.bump_proud(is_shot)
    cavity = cavity - (Pos(lx, ly, z_top-0.2) * Cone(0.4, 0.7, (bz1-z_top)+0.4,
                       align=(Align.CENTER, Align.CENTER, Align.MIN)))

# Last-to-fill vents (rev 8): with the ring feeding from all four sides the flow fronts converge
# on the skin centreline, where no button crown vent reaches — vent it at the same Ø0.8 so the
# converging fronts push their air out instead of sealing a void into the middle of the skin.
for (vx, vy) in EXTRA_VENTS:
    cavity = cavity - (Pos(vx, vy, Z_FLUSH-0.2) * Cone(0.4, 0.7, (bz1-Z_FLUSH)+0.4,
                       align=(Align.CENTER, Align.CENTER, Align.MIN)))

# CORE pip wells are BLIND: the rev8 per-dome pour vent — a vertical hole from each well floor
# down through the core back face — is DELETED. It bled air from the OLD hollow dome; the plunger
# is solid, so there is no dome air pocket to vent. A hole in the well floor only let shot-2 push
# the graphite shot-1 conductive tip out the bottom (tmiller, 2026-07-24). Each well is a sealed
# cup so shot-1 stays put; residual shot-2 air bleeds UP through the 5 cavity crown vents.
# Removal IS the fix — no geometry added here.

# RING RUNNER (rev 8, replaces the rev6 flash gutter): a generous channel ringing the apron in
# the core's parting face. It doubles as the flash catcher the gutter used to be — the RING_OFF
# land between it and the apron is the sealing land everywhere except at the pin gates.
r_out = box(ax0-RING_OFF-RING_W, ay0-RING_OFF-RING_W, PART_Z-RING_D,
            ax1+RING_OFF+RING_W, ay1+RING_OFF+RING_W, PART_Z+0.01)
r_in = box(ax0-RING_OFF, ay0-RING_OFF, PART_Z-RING_D,
           ax1+RING_OFF, ay1+RING_OFF, PART_Z+0.01)
core = core - (r_out - r_in)

# PIN GATES: one per button, cut through the land at the apron-perimeter point NEAREST that
# button (so every button is fed across the SHORTEST possible run of 1.0 mm skin), plus one on
# the +Y end, which owns no button and would otherwise be the last thing to fill.
GATES = []
for (nm, lx, ly, is_shot) in KP.BUTTONS:
    dl, dr, db, dt = lx-ax0, ax1-lx, ly-ay0, ay1-ly
    m = min(dl, dr, db, dt)
    if   m == dl: GATES.append((nm, ax0, ly, 'x'))
    elif m == dr: GATES.append((nm, ax1, ly, 'x'))
    elif m == db: GATES.append((nm, lx, ay0, 'y'))
    else:         GATES.append((nm, lx, ay1, 'y'))
GATES.append(("+Yend", (ax0+ax1)/2, ay1, 'y'))

for (nm, gx, gy, axis) in GATES:
    if axis == 'x':
        x0, x1 = (gx-RING_OFF, gx+0.3) if gx == ax0 else (gx-0.3, gx+RING_OFF)
        core = core - box(x0, gy-GATE_W/2, PART_Z-GATE_H, x1, gy+GATE_W/2, PART_Z)
    else:
        y0, y1 = (gy-RING_OFF, gy+0.3) if gy == ay0 else (gy-0.3, gy+RING_OFF)
        core = core - box(gx-GATE_W/2, y0, PART_Z-GATE_H, gx+GATE_W/2, y1, PART_Z)

# INJECTION PORT + runner (replaces the rev6 gravity basin/funnel): a plain vertical bore down
# from the cavity's top face, tapped 1/4-28 UNF after printing to take the luer-lock fitting
# — a luer syringe locks on and injects. Below the tapped depth it necks to
# the Ø3 sprue, down to the parting plane and along the runner into the apron flange edge —
# still gated OUTSIDE the seal bead, so the gate vestige trims off without breaching the seal.
# Air still leaves by the 5 crown vents (cavity) — the pip wells are blind: inject until every
# crown vent weeps. Vertical bore => FDM prints it round and the tap cuts clean.
z_tap = bz1 - PORT_TAP_DEPTH
cavity = cavity - zpin(PORT_X, PORT_Y, z_tap, bz1+1, PORT_TAP_D/2)          # tapped bore
cavity = cavity - zpin(PORT_X, PORT_Y, PART_Z, z_tap+0.01, SPRUE_D/2)      # sprue
cavity = cavity - (Pos(PORT_X, PORT_Y, bz1-1.0) *                          # 45° tap lead-in
                   Cone(PORT_TAP_D/2, PORT_TAP_D/2+1.0, 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)))
# rev9: no sprue->ring feed trench any more -- the sprue lands in the ring directly (see PORT_Y).

# ===========================================================================
# VALIDATE / REPORT
# ===========================================================================
def _probe(sh, x, y, z, r=0.15):
    """Volume of a tiny probe box at (x,y,z); 0.0 if OUTSIDE (empty intersection => None)."""
    hit = sh & (Pos(x, y, z) * Box(2*r, 2*r, 2*r))
    return 0.0 if hit is None else hit.volume

for nm, sh in (("cavity", cavity), ("core", core)):
    b = sh.bounding_box()
    iv = sh.is_valid; iv = iv() if callable(iv) else iv
    print(f"{nm}: valid {iv}  solids {len(sh.solids())}  vol {round(sh.volume,1)}  "
          f"bbox X[{round(b.min.X,1)},{round(b.max.X,1)}] "
          f"Y[{round(b.min.Y,1)},{round(b.max.Y,1)}] Z[{round(b.min.Z,1)},{round(b.max.Z,1)}]")

print("release / vent checks (SOLID=material present, open=empty):")
for (nm, lx, ly, s) in KP.BUTTONS:
    zt = Z_FLUSH + KP.bump_proud(s)
    roof_up   = _probe(cavity, lx+2.0, ly, zt+1.0) > 1e-9      # cavity roof over crown -> release UP
    crown_vt  = _probe(cavity, lx, ly, zt+1.0, 0.1) <= 1e-9    # crown air-bleed open on-axis
    core_seat = _probe(core, lx+1.6, ly, Z_CONTACT-2.0) > 1e-9 # core body under well -> release DOWN
    well_blind = (_probe(core, lx, ly, Z_CONTACT-0.5, 0.1) > 1e-9 and
                  _probe(core, lx, ly, bz0+0.4, 0.1) > 1e-9)   # well floor + back face SOLID (no leak)
    print(f"  {nm:4s} crown z{zt:.1f}: cavity roof={roof_up}  crown-vent open={crown_vt} | "
          f"core seat={core_seat}  well blind={well_blind}")

# bead groove face: the rev5 bead pokes UP off the flange top (Z {PART_Z}) to Z {PART_Z}+BEAD_H,
# so its groove is a void in the CAVITY (above the parting plane). Probe the gland centreline.
KCX, KCY = KP.KEY_CX-KP.OFFSET_X, KP.KEY_CY-KP.OFFSET_Y
bz = PART_Z + KP.BEAD_H*0.5
bead_pts = [(KCX+KP.GL_W/2, KCY), (KCX-KP.GL_W/2, KCY), (KCX, KCY+KP.GL_L/2), (KCX, KCY-KP.GL_L/2)]
cav_void = all(_probe(cavity, x, y, bz, 0.1) <= 1e-9 for (x, y) in bead_pts)
print(f"bead groove: on flange TOP, pokes up to Z{PART_Z+KP.BEAD_H:.1f}; cavity void along gland CL={cav_void} "
      f"=> groove in CAVITY (fixes rev4 wrong-face)")

# injection port: the feed must be open all the way top face -> tapped bore -> sprue -> runner -> apron.
port_open = all(_probe(cavity, PORT_X, PORT_Y, z, 0.1) <= 1e-9
                for z in (bz1-0.5, z_tap+0.5, z_tap-0.5, PART_Z+0.5))
print(f"injection port @({PORT_X:.1f},{PORT_Y:.1f}) Ø{PORT_TAP_D} x {PORT_TAP_DEPTH:.0f} deep, tap 1/4-28 UNF: "
      f"feed open={port_open} | "
      f"wall to +Y face={by1-PORT_Y-PORT_TAP_D/2:.1f}  bead clearance={PORT_Y-PORT_TAP_D/2-_bead_y1:.1f}  "
      f"peg gap={((reg[1][0]-PORT_X)**2+(reg[1][1]-PORT_Y)**2)**0.5 - PORT_TAP_D/2 - 2.5:.1f}")

# ring + gates: the ring must be open all the way round (probe each side mid-span at ring depth),
# every pin gate must actually be cut through the land, and the sprue must reach the ring.
zr = PART_Z - RING_D/2
ring_mid = RING_OFF + RING_W/2
ring_open = {"-X": (ax0-ring_mid, (ay0+ay1)/2), "+X": (ax1+ring_mid, (ay0+ay1)/2),
             "-Y": ((ax0+ax1)/2, ay0-ring_mid), "+Y": ((ax0+ax1)/2, ay1+ring_mid)}
ring_ok = {k: _probe(core, x, y, zr, 0.2) <= 1e-9 for k, (x, y) in ring_open.items()}
feed_ok = _probe(core, PORT_X, ay1+ring_mid, zr, 0.2) <= 1e-9
print(f"ring runner {RING_W}x{RING_D} (land {RING_OFF}): open {ring_ok}  sprue->ring={feed_ok}")

# each gate: probe the middle of its land at gate height — must be EMPTY (cut through).
zg = PART_Z - GATE_H/2
print(f"pin gates {GATE_W}x{GATE_H} — one per button at its nearest flange point:")
for (nm, gx, gy, axis) in GATES:
    px = gx - RING_OFF/2 if (axis == 'x' and gx == ax0) else gx + RING_OFF/2 if axis == 'x' else gx
    py = gy - RING_OFF/2 if (axis == 'y' and gy == ay0) else gy + RING_OFF/2 if axis == 'y' else gy
    print(f"  {nm:6s} gate @({gx:5.1f},{gy:5.1f}) {axis}-axis: open={_probe(core, px, py, zg, 0.1) <= 1e-9}")

# BALANCE: flow path is what actually equalises fill, so report it. Every button is fed across
# the skin from the window (plug) edge nearest its own gate.
pw, pl = KP.WIN_W - 0.2, KP.WIN_L - 0.2                 # window plug = the skin's feed perimeter
px0, px1, py0, py1 = KCX-pw/2, KCX+pw/2, KCY-pl/2, KCY+pl/2
paths = {nm: min(lx-px0, px1-lx, ly-py0, py1-ly) for (nm, lx, ly, s) in KP.BUTTONS}
print("skin flow path per button (mm from the window edge it is gated against):")
for nm, d in paths.items():
    print(f"  {nm:4s} {d:5.2f}")
print(f"  -> worst {max(paths.values()):.2f} mm, spread {max(paths.values())/min(paths.values()):.2f}x "
      f"(single +Y end gate was 40.7 mm / 3.0x)")

# FDM PRINTABILITY GATE (2026-07-22, after the rebate-lip ledge drooped on the bed): scan each
# half for unsupported planar overhangs in ITS print orientation (BUILD.md: cavity-face-up =
# print-up model -Z, bed at the roof; core-face-up = print-up model +Z). Wide findings fail the
# build unless waived with a reason — a defect class isn't fixed until its recurrence is a
# build failure.
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..")))
from fdm_check import unsupported_overhangs
_CAV_WAIVERS = [((PORT_X, PORT_Y, z_tap), 4.0,
                 "port counterbore shoulder: annular bridge enclosed by the bore wall all round; "
                 "sags harmlessly and the 1/4-28 tap cuts it anyway")]
_CORE_WAIVERS = [((x, y, bz0 + TRAP_D), 4.0,
                  "nut-trap roof: a 5.7 mm hex bridge enclosed by the trap walls all round; "
                  "the nut is pulled up against it, so a little sag costs nothing")
                 for (x, y) in clamps]
for _nm, _s, _up, _wv in (("cavity", cavity, (0, 0, -1), _CAV_WAIVERS),
                          ("core",   core,   (0, 0,  1), _CORE_WAIVERS)):
    _fdm, _wvd = unsupported_overhangs(_s, _up, waivers=_wv)
    for _r in _wvd:
        print(f"fdm {_nm}: waived {_r}")
    for _r in _fdm:
        print(f"fdm {_nm}: FLAG {_r}")
    assert not _fdm, f"{_nm}: unsupported planar overhang(s) in print orientation — fix or waive"
print("fdm printability: cavity + core clean in their print orientations")

export_step(cavity, os.path.join(OUT, "mold_cavity_b123d.step"))
export_step(core, os.path.join(OUT, "mold_core_b123d.step"))
# Print-oriented copies — slice from THESE. The cavity prints model -Z up, so its model-frame
# STEP is upside down relative to the printer; that mismatch made a pre-print audit report a
# 90 deg / 43 mm overhang that does not exist (2026-08-03).
from fdm_check import print_oriented
_pd = os.path.join(OUT, "print")
os.makedirs(_pd, exist_ok=True)
for _n, _s, _up in (("mold_cavity", cavity, (0, 0, -1)), ("mold_core", core, (0, 0, 1))):
    export_step(print_oriented(_s, _up), os.path.join(_pd, _n + "_b123d.step"))
print("wrote mold_{cavity,core}_b123d.step  (+ print/ copies, print-up = +Z)")
