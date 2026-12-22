"""
CID case — one-piece screen + keypad BRACKET (cid_bracket.step).  Internal frame, one flat underside at
BRK_BOT, screwed UP into 6 lid ceiling posts with self-tap M2.5 (4 keypad posts KEY_BOSS + 2 front screen
posts SCR_POST). It does two jobs:

  SCREEN  a plate under the 2.0" LCD module bears on its PCB back with a pad + locating pin at each of its
          4 M2 holes (the vendor standoffs come off) and holds the glass up in the lid's registration
          pocket while the silicone bond cures, and after. An opening under the module's front PH2.0
          header lets the mated plug and the harness drop through, to run back to J5 under the plate.
  KEYPAD  a clamp ring (= the silicone flange footprint) presses the flange UP into the lid's bead gland,
          and carries the contact PCB at the stroke gap: PCB ledge + 4 locating pins through the board's
          O2.2 holes, J4 solder-land relief. Above the PCB top the aperture widens to the silicone web's
          land, so the web's ends land on the ring's end LEDGES; the ring's inner top edge is chamfered to
          clear the flange gusset; a vent slot lets the web's pocket network breathe out the front.

PRINT: flat underside (BRK_BOT) down, as exported. Zero supports.
"""
from cid_params import *

G = kp.FLANGE_GUSSET
_holes, _pcb = lcd_mount_holes()                          # module PCB M2-hole centres + its bbox (back Z24.30, front Z25.90)
_pcb_back = _pcb.min.Z
_lx0, _lx1, _ly0, _ly1 = kp.web_land()
LAND_W, LAND_L = _lx1 - _lx0, _ly1 - _ly0                 # silicone web land below the flange (28.0 x 49.6)
LAND_R = 2.0                                              # = the web's corner radius (gen_keypad cav_r)
PCB_AP_W, PCB_AP_L = KEY_AP_W + 2*CPCB_FIT, KEY_AP_L + 2*CPCB_FIT          # 28.2 x 47.2 — contact-PCB pocket
WEB_AP_W, WEB_AP_L = LAND_W + 2*CPCB_FIT, LAND_L + 2*CPCB_FIT              # 28.2 x 49.8 — web-land aperture
PLATE_T = 1.4                                             # screen plate thickness (BRK_BOT -> 22.3, as rev U)
PAD_R   = 2.0                                             # bearing pad under each M2 hole: the O3.46-AF standoff's footprint, clear of the PCB's back parts
PIN_D   = LCD_HOLE_D - 2*CPCB_FIT                         # 1.8 locating pin in the O2.0 hole, flush with the PCB front
TAB = 3.0                                                 # half-width of a keypad screw tab
SCR_TAB = 3.0 + M25_CLR_D/2                           # half-size of a screen-post tab: 3 mm of plastic round its bore

# --- KEYPAD clamp ring: flange footprint, BRK_BOT -> flange bottom --------------------------------
ring = Pos(KEY_CX, KEY_CY, BRK_BOT) * extrude(RectangleRounded(KRING_W, KRING_L, KRING_R), amount=KEY_FLANGE_BOT - BRK_BOT)
ring -= Pos(KEY_CX, KEY_CY, BRK_BOT - 0.1) * extrude(RectangleRounded(WEB_AP_W, WEB_AP_L, LAND_R + CPCB_FIT), amount=KEY_FLANGE_BOT - BRK_BOT + 0.2)
# END LEDGES: the silicone web runs past both PCB ends and lands here, flush with the PCB top. Added back as
# full-width blocks (not a second, narrower cut) so each ledge is a clean 1.3-wide face right to the walls.
for _s in (-1, 1):
    _y0, _y1 = sorted((KEY_CY + _s * PCB_AP_L/2, KEY_CY + _s * (WEB_AP_L/2 + 0.5)))
    ring += box(KEY_CX - WEB_AP_W/2 - 0.5, _y0, BRK_BOT, KEY_CX + WEB_AP_W/2 + 0.5, _y1, kp.FINGERS)
# 45deg chamfer on the ring's inner top edge, 0.1 off the silicone gusset all round
_c = 0.1 * 2 ** 0.5
ring -= loft([Pos(KEY_CX, KEY_CY, KEY_FLANGE_BOT - G - 0.04) * RectangleRounded(WEB_AP_W, WEB_AP_L, LAND_R + CPCB_FIT),
              Pos(KEY_CX, KEY_CY, KEY_FLANGE_BOT + 0.01) * RectangleRounded(LAND_W + 2*(G + _c + 0.01), LAND_L + 2*(G + _c + 0.01), LAND_R + G + _c)])
# PCB ledge (the board rests on it) Z BRK_BOT -> CPCB_BOT, with a foot under each of the 4 locating pins. Its
# outer corners are square (that edge is buried in the ring wall); each foot meets the inner edge through an
# R0.5 fillet.
_feet = [(hx - KEY_CX, hy - KEY_CY) for (hx, hy) in kp.PCB_HOLES]
_lip = Rectangle(KEY_AP_W + 1.0, KEY_AP_L + 1.0) - RectangleRounded(KEY_AP_W - 4.0, KEY_AP_L - 4.0, 2.0)
for (fx, fy) in _feet:
    _lip += Pos(fx, fy) * Circle(CPCB_PIN_FOOT_R)
_lip = fillet([v for v in _lip.vertices()
               if min(((v.X - fx)**2 + (v.Y - fy)**2) ** 0.5 for (fx, fy) in _feet) < CPCB_PIN_FOOT_R + 0.01], radius=0.5)
ring += Pos(KEY_CX, KEY_CY, BRK_BOT) * extrude(_lip, amount=CPCB_BOT - BRK_BOT)
# PCB LOCATING PINS through the board's 4 O2.2 holes, flush with the board top
for (hx, hy) in kp.PCB_HOLES:
    ring += Pos(hx, hy, CPCB_BOT) * Cylinder(CPCB_PIN_D/2, CPCB_T, align=(C, C, MN))
# J4 HARNESS RELIEF: the harness wires solder FLAT to 4 lands on the board's underside; keep the ledge off them
ring -= box(KJ4_X0, KJ4_Y0, CPCB_BOT - 1.1, KJ4_X1, KJ4_Y1, CPCB_BOT + 0.1)
# VENT SLOT: the web's pocket network vents out its SHOT-end notch; carry that out through the ring's front wall
_vx = kp.to_case(kp.BUTTONS[0][1], 0)[0]
_vy0, _vy1 = KEY_CY - KRING_L/2 - 0.1, KEY_CY - WEB_AP_L/2 + 0.1
_vtri = Polyline((_vx - kp.WEB_VENT_W/2, kp.FINGERS - 0.01), (_vx + kp.WEB_VENT_W/2, kp.FINGERS - 0.01), (_vx, kp.FINGERS + 1.1), close=True)
ring -= Plane.XZ.offset(-_vy0) * extrude(make_face(_vtri), amount=-(_vy1 - _vy0))       # peaked roof (48deg): prints unsupported
brk = ring

# --- SCREEN plate: under the module, BRK_BOT -> BRK_BOT + PLATE_T, front wall -> the keypad ring -------
# As wide as the clamp ring and run into it past its corner radius, so its sides continue straight into the ring's.
_mb = lcd_module().bounding_box()
_px0, _px1 = KEY_CX - KRING_W/2, KEY_CX + KRING_W/2
assert _px0 <= _mb.min.X + 0.05 and _px1 >= _mb.max.X - 0.05, "the screen plate must span the module"
plate = box(_px0, IY0 + 0.2, BRK_BOT, _px1, KEY_CY - KRING_L/2 + KRING_R, BRK_BOT + PLATE_T)
# opening under the module's front PH2.0 header: the header body + the mated PHR-8 plug (mouth rearward) and the
# harness bend drop through; behind it the harness runs back to J5 under the plate
_hdr = min(lcd_module().solids(), key=lambda s: s.bounding_box().min.Z).bounding_box()   # the deepest solid = the header
HDR_OPEN = (_hdr.min.X - 0.6, _hdr.min.Y - 1.0, _hdr.max.X + 0.6, _hdr.min.Y + DISP_PLUG_REAR + 5.0)
assert all(hx + PAD_R <= HDR_OPEN[0] - 0.1 or hx - PAD_R >= HDR_OPEN[2] + 0.1 for (hx, hy) in _holes if HDR_OPEN[1] < hy < HDR_OPEN[3]),     "a bearing pad overhangs the header opening (it would print as an unsupported sliver)"
plate -= Pos((HDR_OPEN[0] + HDR_OPEN[2])/2, (HDR_OPEN[1] + HDR_OPEN[3])/2, BRK_BOT - 0.1) * extrude(
    RectangleRounded(HDR_OPEN[2] - HDR_OPEN[0], HDR_OPEN[3] - HDR_OPEN[1], 2.0), amount=PLATE_T + 0.2)
for (hx, hy) in _holes:                                  # bearing pad up to the PCB back + a pin through the M2 hole
    plate += Pos(hx, hy, BRK_BOT + PLATE_T) * Cylinder(PAD_R, _pcb_back - BRK_BOT - PLATE_T, align=(C, C, MN))
    plate += Pos(hx, hy, _pcb_back) * Cylinder(PIN_D/2, _pcb.size.Z, align=(C, C, MN))
brk += plate

# --- screw TABS to the 6 ceiling posts: BRK_BOT -> KEY_BOSS_BOT (every post ends at the same plane) ---
for (bx, by) in KEY_BOSS:
    if by < KEY_CY:
        brk += box(bx - TAB, by - TAB, BRK_BOT, bx + TAB, KEY_CY - KRING_L/2 + 1.0, KEY_BOSS_BOT)     # front: into the ring + plate
    else:
        brk += box(bx - TAB, KEY_CY + KRING_L/2 - 1.0, BRK_BOT, bx + TAB, IY1 - 0.1, KEY_BOSS_BOT)   # rear: ring -> 0.1 off the rear wall
for (px, py) in SCR_POST:                                # front screen posts: a square tab tied into the plate
    _t0, _t1 = (px - SCR_TAB, _px0 + 0.5) if px < KEY_CX else (_px1 - 0.5, px + SCR_TAB)
    brk += box(_t0, py - SCR_TAB, BRK_BOT, _t1, py + SCR_TAB, KEY_BOSS_BOT)
for (px, py) in KEY_BOSS + SCR_POST:                     # M2.5 clearance bores
    brk -= Pos(px, py, BRK_BOT - 0.1) * Cylinder(M25_CLR_D/2, KEY_BOSS_BOT - BRK_BOT + 0.2, align=(C, C, MN))

# GATE — plastic round every bore: >= KEY_TAB_WALL_MIN ahead of the keypad bores, >= 3.0 round the screen bores
for (px, py) in KEY_BOSS:
    _edge = (py - TAB) if py < KEY_CY else (IY1 - 0.1)
    _wall = abs(py - _edge) - M25_CLR_D/2
    assert _wall >= KEY_TAB_WALL_MIN - 1e-9, "keypad tab at Y%.1f leaves %.2f mm past its bore" % (py, _wall)
try:    brk = fillet(brk.edges().group_by(Axis.Z)[0], radius=0.5)
except Exception: pass

# GATE — no sharp re-entrant notch (a crack starter): at every section through the plate, ledge, tabs and
# ring, a corner whose narrow wedge is void must open at least NOTCH_MIN_DEG.
NOTCH_MIN_DEG = 80.0
def _notches(part, z):
    from math import acos, degrees
    found = []
    for f in section(part, Plane.XY.offset(z)).faces():
        for w in [f.outer_wire()] + list(f.inner_wires()):
            for v in w.vertices():
                p = Vector(v.X, v.Y, z)
                ds = [e.tangent_at(0) if (e.start_point() - p).length < 1e-4 else -e.tangent_at(1)
                      for e in w.edges() if (e.start_point() - p).length < 1e-4 or (e.end_point() - p).length < 1e-4]
                if len(ds) != 2:
                    continue
                a, b = ds[0].normalized(), ds[1].normalized()
                ang = degrees(acos(max(-1.0, min(1.0, a.dot(b)))))
                if ang < NOTCH_MIN_DEG and f.distance_to(p + (a + b).normalized() * 0.05) > 1e-6:
                    found.append((round(p.X, 2), round(p.Y, 2), round(z, 2), round(ang, 1)))
    return found
_bad = [n for z in (BRK_BOT + 0.6, BRK_BOT + 1.2, KEY_BOSS_BOT - 0.3, KEY_FLANGE_BOT - 0.3) for n in _notches(brk, z)]
assert not _bad, "sharp re-entrant notch(es) in the bracket outline (x, y, z, deg): %s" % _bad

finish("cid_bracket", brk, print_up=(0, 0, 1))
