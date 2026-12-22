"""
CID case — FIT VERIFICATION.  Imports the 6 printed parts from out/ + the real component models
from case/hardware/ at their README fit transforms, then checks every meaningful pair
intersection, the clamshell closure, and that each printed part is one valid solid.

Run after any regeneration:   python verify_fits.py

Rev V geometry:
  - FRONT display is the Waveshare 2inch LCD Module (case/hardware/2inch-lcd-module.stp, standoffs removed),
    placed by cid_params.lcd_module() (the SAME placement cid_top and cid_bracket read). No pane: the glass
    sits in the lid's registration pocket and is sealed to it with silicone; the SCREEN gates below check the
    opening, the bond line, the registration and that the bracket bears on the module PCB.
  - cid_bracket is the one-piece screen + keypad bracket (replaces both retainers).
  - REAR contacts: four brass M2.5 screws driven from inside through Keystone 4004 solder lugs (tabs bent
    over the heads), a 2x2 square with ends flush in the rear face. The charging clip (cid_charger) is checked seated over the closed case:
    it touches only at its bump preloads, and its four 0868-0 pins at mid stroke put each plunger tip on
    its screw end; fitted upside down, no plunger touches a screw end.
  - T1 (pre-print gate): the display harness's MATED plug + cable egress behind the module are under test
    (see the T1 block at the bottom: mated-plug envelope, corridor bend, bracket opening pass-through,
    the run under the bracket, J5/SHR-08V-S far end).

PASS = every pair at 0 except the documented intended contacts:
  base-battery   ~4-8 mm^3 — a micron-thin sheet over the whole cell footprint (the battery
                 STEP's bottom face sits ~5 um below Z0). Floor-contact boolean artifact.
  keypad seal    the sealed OVERLAY clears the case + bracket (top-keypad/brk-keypad ~0);
                 its flange-TOP bead seating in the case gland is verified by the positive
                 'SEAL bead-in-gland' term (~107 mm^3, must be >= 40 — a wrong-face bead reads ~0).
  top-vs-base    = the parting RIB biting the 1 mm gasket (its area x PRIB_H; halves modelled coincident).
"""
from build123d import *
import os
import cid_params as CP   # shared geometry (lcd_module + screen/contact constants) — one source of truth

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
HW = os.path.normpath(os.path.join(HERE, "..", "hardware"))
KPD = os.path.normpath(os.path.join(HERE, "..", "..", "keypad", "models"))
import sys as _sys; _sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "keypad"))); import keypad_params as KP

def rd_out(n):  return import_step(os.path.join(OUT, n + ".step"))
def rd_hw(n):   return import_step(os.path.join(HW, n))

# printed parts (REV T: cid_screen_retainer is now under test — it holds the back-mount 1.69" LCD)
parts = {n: rd_out(n) for n in ("cid_base", "cid_top", "cid_laser_clip", "cid_bracket", "cid_charger")}
for n, s in parts.items():
    valid = s.is_valid() if callable(s.is_valid) else s.is_valid
    ok = valid and len(s.solids()) == 1
    print("%s %-20s valid=%s solids=%d vol=%.1f" % ("OK " if ok else "***", n, valid, len(s.solids()), s.volume))
base, top = parts["cid_base"], parts["cid_top"]
clip, brk, chg = parts["cid_laser_clip"], parts["cid_bracket"], parts["cid_charger"]

# components at the README fit transforms (models in case/hardware/ since 2026-07-02)
board = Pos(-96, 215, 13.2) * rd_hw("main-board3.step")   # REV T3f: underside raised 0.5 (was 12.7) for USB barrel clearance
bat   = Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * rd_hw("GM-NM103450-PCB-filler.stp"))
las   = CP.laser_module()   # the shared placement: optics to the window (yaw about its own bbox centre), face on the pane
lcd   = CP.lcd_module()   # 2.0" LCD, the shared placement (glass up in the lid pocket, PH2.0 header end to the front)
kp    = Pos(KP.OFFSET_X, KP.OFFSET_Y, KP.OFFSET_Z) * import_step(os.path.join(KPD, "cid_keypad_b123d.step"))   # (4, 66, 26.5) — sourced from kp so it can't drift from the scoot
cpcb  = CP.contact_pcb()   # real R3.0 corners + 4 O2.2 holes (the bracket pins pass through them)
lpn   = Pos(6, CP.LAS_LAND_Y, 0.2) * Box(CP.LAS_PANE_W, 1.5, CP.LAS_PANE_H, align=(Align.MIN,)*3)   # pane BONDED to the LAS_LAND_Y land
# Rear contacts (cid_params CHG_*): the four M2.5 x M25_L brass screws seated on the boss, their shanks drawn at
# the pilot diameter (the threads cut into the plastic by design) with ISO 7045 pan heads; the clip's four
# 0868-0 pins (mm0868) at their seated stroke.
_scr = (Cylinder(CP.M25_PILOT_D / 2, CP.M25_L, rotation=(-90, 0, 0), align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Cylinder(CP.M25_HEAD_D / 2, 1.75, rotation=(90, 0, 0), align=(Align.CENTER, Align.CENTER, Align.MIN)))
scr = Compound([Pos(x, CP.OY1 - CP.M25_L, z) * _scr for x, z in CP.CHG_PTS])
lugs = Compound([CP.chg_lug(x, z) for x, z in CP.CHG_PTS])   # ring on the boss, tab bent over the head
_pin = Rotation(90, 0, 0) * CP.MM.pin(CP.CHG_COMP)
pins = Compound([Pos(x, CP.OY1 + CP.MM.PISTON_PROUD - CP.CHG_COMP, z) * _pin for x, z in CP.CHG_PTS])

for nm, s, want in (("laser", las, "Y 1.00..47.80 Z 1.00..14.00 (face on the pane back Y1.0)"),
                    ("board", board, "Y ~51..115 Z 13.2..19.0"),
                    ("LCD", lcd, "X 3.50..38.50 Y 3.20..61.20 Z 18.70..28.30 (glass 28.3 = 0.2 bond line under the pocket floor)"),
                    ("screws", scr, "X 14.50..27.50 Y 126.05..135.80 Z 2.50..14.50 (2x2, ends flush in the rear face)"),
                    ("pins", pins, "X 15.41..26.59 Y 135.80..149.90 Z 3.41..13.59 (plunger tips on the rear face)"),
                    ("lugs", lugs, "X 13.80..28.20 Y 121.98..128.21 Z 1.30..15.70 (rings on the boss, tabs bent over the heads, away from the square's centre)")):
    b = s.bounding_box()
    print("bbox %-10s X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f   (expect %s)" %
          (nm, b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z, want))

# --- T3 BORESIGHT GATE: the laser-mount redesign (bond pane, no wings) must NOT move the module. Pin
# the fit transform's datum registration — RX X-datum edge ~34.45 (against the X34.5 pillar), module
# bbox min X8.45 / Z0.96 (cradle Z-datum 0.95). If this trips, the boresight shifted -> STOP. ---
_lb = las.bounding_box()
assert abs(_lb.max.X - 34.45) < 0.1, "BORESIGHT MOVED: module RX edge %.3f != 34.45 (X34.5 datum)" % _lb.max.X
assert abs(_lb.min.X - 8.45) < 0.1 and abs(_lb.min.Z - 0.96) < 0.1, \
    "BORESIGHT MOVED: module bbox X0=%.3f Z0=%.3f (want 8.45 / 0.96)" % (_lb.min.X, _lb.min.Z)
print("boresight OK: RX X-datum edge %.3f (pillar 34.5), Z-datum bottom %.3f (cradle 0.95)" % (_lb.max.X, _lb.min.Z))

# --- T3 SMOOTH GATE: the shell must be a SMOOTH rectangle — nothing proud of the uniform outer faces
# beyond the parting rib (+Z). A proud side boss or a leftover
# scallop would move a half's X-extent off the nominal OX0..OX1 envelope; the front (-Y) likewise. ---
for _nm, _half in (("base", base), ("top", top)):
    _hb = _half.bounding_box()
    assert abs(_hb.min.X - CP.OX0) < 0.15 and abs(_hb.max.X - CP.OX1) < 0.15, \
        "SMOOTH GATE: %s X %.2f..%.2f != nominal %.1f..%.1f (proud side feature or stray scallop?)" % (_nm, _hb.min.X, _hb.max.X, CP.OX0, CP.OX1)
    assert _hb.min.Y > CP.OY0 - 0.15, "SMOOTH GATE: %s front Y %.2f proud of the %.1f face" % (_nm, _hb.min.Y, CP.OY0)
print("smooth OK: both halves flat to the nominal %.1f-wide envelope (only the parting rib stands proud)" % (CP.OX1-CP.OX0))

INTENDED = {"base-battery": 10.0, "base-laser": 3.0, "top-vs-base(closure)": CP.parting_rib_2d().area * CP.PRIB_H * 1.05}   # closure = the rib biting the gasket, +5%
# top-keypad / brk-keypad are ~0 (the sealed overlay clears the case + bracket). The keypad
# seal is the separate positive SEAL term below.
# top-vs-base: the parting RIB (its own area x PRIB_H) bites the 1 mm gasket; halves modelled coincident (a gross misclosure still fails).
pairs = [
    ("top-vs-base(closure)", top, base), ("base-laser", base, las), ("base-board", base, board),
    ("base-battery", base, bat), ("base-laser_pane", base, lpn), ("laser_pane-laser", lpn, las),
    ("clip-laser", clip, las), ("top-laser", top, las),
    # front display + one-piece bracket
    ("top-LCD", top, lcd), ("brk-top", brk, top), ("brk-LCD", brk, lcd), ("brk-board", brk, board),
    ("base-brk", base, brk), ("base-LCD", base, lcd), ("brk-laser", brk, las), ("LCD-keypad", lcd, kp),
    # rear contacts: the screws and lugs on their boss; the clip over the closed case
    ("screws-base", scr, base), ("screws-board", scr, board), ("screws-battery", scr, bat),
    ("lugs-base", lugs, base), ("lugs-screws", lugs, scr), ("lugs-top", lugs, top), ("lugs-brk", lugs, brk), ("lugs-board", lugs, board),
    ("chg-base", chg, base), ("chg-top", chg, top), ("chg-keypad", chg, kp), ("pins-chg", pins, chg),
    ("top-keypad", top, kp), ("top-contactPCB", top, cpcb), ("brk-keypad", brk, kp),
    ("brk-contactPCB", brk, cpcb),
    ("base-clip", base, clip), ("top-board", top, board),
    ("LCD-board", lcd, board),
]
def ivol(a, b):
    """Pairwise per-solid intersection volume. build123d's `a & b` mishandles multi-solid
    vendor compounds (returns phantom volume); intersecting solid-by-solid matches FreeCAD."""
    sa = a.solids() or [a]
    sb = b.solids() or [b]
    tot = 0.0
    for x in sa:
        for y in sb:
            c = x & y
            if c is not None:
                tot += c.volume
    return tot

fails = 0
for name, a, b in pairs:
    try:
        v = ivol(a, b)
    except Exception as e:
        v = -1.0; print("ERR", name, e)
    lim = INTENDED.get(name, 2.0)
    flag = "OK " if 0 <= v <= lim else "***"
    if flag == "***": fails += 1
    tag = "  (intended contact)" if name in INTENDED and v > 2.0 else ""
    print("%s %-22s %10.3f mm^3%s" % (flag, name, v, tag))

# rear contacts, positive gate: every screw end is flush in the rear face and every seated plunger tip lands on
# its screw end, coaxial (screws and pins share CHG_PTS)
for _s, _p in zip(scr.solids(), pins.solids()):
    _bs, _bp = _s.bounding_box(), _p.bounding_box()
    assert abs(_bs.max.Y - CP.OY1) < 1e-6, "screw end at Y%.3f, not flush in the rear face Y%.3f" % (_bs.max.Y, CP.OY1)
    assert abs(_bp.min.Y - CP.OY1) < 1e-6, "plunger tip at Y%.3f, not on the rear face Y%.3f" % (_bp.min.Y, CP.OY1)
    assert abs(_bs.center().X - _bp.center().X) < 1e-6 and abs(_bs.center().Z - _bp.center().Z) < 1e-6, "pin off its screw"
# clip fitted upside down (turned 180 deg about the case's Y axis): no plunger may touch any screw end
_flip = min(((x - (2 * CP.CHG_X - fx)) ** 2 + (z - (CP.OZ0 + CP.OZ1 - fz)) ** 2) ** 0.5
            for x, z in CP.CHG_PTS for fx, fz in CP.CHG_PTS)
_touch = 2.5 / 2 + CP.MM.PISTON_D / 2 + 0.5   # M2.5 screw end + plunger radii + 0.5 for the clip's play
assert _flip >= _touch, "upside-down clip: a plunger lands %.2f mm from a screw centre (keep >= %.2f)" % (_flip, _touch)
print("contacts OK: %d plunger tips on flush screw ends at %.2f mm stroke, %.1f N on the case; upside down the nearest "
      "plunger is %.2f mm off a screw centre" % (CP.CHG_N, CP.CHG_COMP, CP.CHG_N * CP.MM.FORCE_MID_G * 9.81e-3, _flip))

# ---- SEAL-INTERFACE CHECK (REV S17 — the positive term the old suite lacked) -------------------
# The overlay's flange-TOP bead MUST occupy the case GLAND groove. A wrong-face or misaligned bead
# (the rev4 underside-bead bug) reads ~0 here and FAILS loudly, so a 0-collision "pass" can no
# longer hide an empty gland. The gland void is built from the SAME keypad_params the parts use.
_gv = Pos(KP.KEY_CX, KP.KEY_CY, KP.PANEL_INNER) * extrude(
    RectangleRounded(KP.GL_W+KP.GLAND_WIDE, KP.GL_L+KP.GLAND_WIDE, KP.GL_R+KP.GLAND_WIDE/2)
    - RectangleRounded(KP.GL_W-KP.GLAND_WIDE, KP.GL_L-KP.GLAND_WIDE, max(KP.GL_R-KP.GLAND_WIDE/2, 0.3)),
    amount=KP.GLAND_DEEP)
SEAL_MIN = 40.0
seal = ivol(kp, _gv)
if not (seal >= SEAL_MIN): fails += 1
print("%s %-22s %10.3f mm^3  (bead-in-gland; must be >= %.0f — a wrong-face/misaligned bead reads ~0)"
      % ("OK " if seal >= SEAL_MIN else "***", "SEAL bead-in-gland", seal, SEAL_MIN))

# ---- LASER MOUNT (rev U): printed into the base, no insert. The blade's nub + hook reach LAS_PRELOAD into the
# head when free, so base-laser MUST read a small positive overlap: 0 would mean the spring no longer touches.
_pre = ivol(base, las)
if not (0.5 <= _pre <= INTENDED["base-laser"]): fails += 1
print("%s %-22s %10.3f mm^3  (spring nub + hook preload; must be 0.5..%.1f — 0 means the spring misses the head)"
      % ("OK " if 0.5 <= _pre <= INTENDED["base-laser"] else "***", "LASER spring preload", _pre, INTENDED["base-laser"]))
_face = las.bounding_box().min.Y - lpn.bounding_box().max.Y
if abs(_face) > 0.01: fails += 1
print("%s %-22s laser face Y%.2f vs pane back Y%.2f = %.3f (must be 0: the face bears on the pane)"
      % ("OK " if abs(_face) <= 0.01 else "***", "LASER face on pane", las.bounding_box().min.Y, lpn.bounding_box().max.Y, _face))

# ==== T1 DISPLAY-HARNESS CHECKS: mated plug + cable egress behind the module =========================
# The 2.0" module's back header is a PH2.0 8-ckt side-entry shroud at the FRONT end (STEP: body 8.5 deep x
# 19.9 wide x 5.6 high, closed back toward -Y, mouth toward +Y / the board). Its wire-side mate is a JST
# PHR-8 housing; the far end is J5 on the main board (SM08B-SRSS-TB + SHR-08V-S).
# DATASHEET SOURCES:
#  [SH]   JST eSH datasheet, jst-mfg.com/product/pdf/eng/eSH.pdf: SHR-08V-S housing 8-ckt A=7.0
#         B=9.0 wide, body 5.0 long x 2.8 high; applicable wire AWG#32-#28, INSULATION OD 0.4-0.8.
#  [PH]   JST ePH datasheet (reference/JST_PH_datasheet.pdf, read 2026-11-24): PHR-8 A=14.0 B=17.8, 6.85
#         long x 4.5 high (p.3); S8B-PH-K-S side entry 7.6 deep x 4.8 high (p.3); mated side-entry
#         assembly (9.6) deep from the header back face x (4.8) high (p.1); wire AWG#32-#24, OD 0.5-1.5.
#         This header is 8.5 deep, so the plug rear sits CP.DISP_PLUG_REAR = 10.5 behind its back face.
#  [BEND] NASA-STD-8739.4 (workmanship): min static bend radius = 3 x OD for a single wire.
# SCOPE: the open-bay run under the bracket back to J5 is free air by inspection; the modelled tight spots
# are the mated plug, the drop through the bracket's header opening, the run under the bracket plate,
# and the J5 headroom.
WIRE_OD   = 0.8       # harness wire insulation OD (JST SH caps it at 0.8 [SH] -> 28 AWG thin-wall)
WIRE_OD_FAT = 1.0     # fat-wire envelope (stock no-name pigtail)
BEND_R    = 3.0 * WIRE_OD_FAT   # 3.0 — min bend radius on the fat-wire envelope [BEND]

conn = min(lcd.solids(), key=lambda s: s.bounding_box().min.Z)   # the header = the deepest module solid
cb = conn.bounding_box()
HDR_BACK_Y   = cb.min.Y                   # header body closed back face (front end)
HOUSE_REAR_Y = HDR_BACK_Y + CP.DISP_PLUG_REAR   # mated PHR-8 rear face [PH]
HOUSE_W      = CP.DISP_PLUG_W             # PHR-8 width B [PH]
_pcb_back    = CP.lcd_mount_holes()[1].min.Z   # module PCB back face
HOUSE_BOT_Z  = cb.min.Z                   # the plug sits inside the header shroud: no deeper than the header body
_hx = (cb.min.X + cb.max.X) / 2
house = CP.box(_hx-HOUSE_W/2, HOUSE_REAR_Y-CP.DISP_PLUG_L, HOUSE_BOT_Z, _hx+HOUSE_W/2, HOUSE_REAR_Y, _pcb_back)
# cable: A the down-bend behind the housing through the bracket's header opening; B the run under the
# bracket plate toward the board (0.1 air over the board top, 0.1 under the bracket).
_bt = board.bounding_box().max.Z
cableA = CP.box(_hx-5.0, HOUSE_REAR_Y, _bt + 0.1, _hx+5.0, HOUSE_REAR_Y + BEND_R + WIRE_OD_FAT + 0.4, _pcb_back - 0.25)
cableB = CP.box(_hx-5.0, HOUSE_REAR_Y + BEND_R, _bt + 0.1, _hx+5.0, CP.KEY_CY - CP.KRING_L/2, CP.BRK_BOT - 0.1)
cable = cableA + cableB
for nm, sh in (("disp housing", house), ("disp cable", cable)):
    b = sh.bounding_box()
    print("bbox %-12s X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" % (nm, b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z))

t1_pairs = [
    ("T1 house-brk", house, brk), ("T1 house-top", house, top), ("T1 house-base", house, base),
    ("T1 house-board", house, board), ("T1 house-laser", house, las),
    ("T1 cable-brk", cable, brk), ("T1 cable-top", cable, top), ("T1 cable-base", cable, base),
    ("T1 cable-LCD", cable, lcd), ("T1 cable-laser", cable, las), ("T1 cable-clip", cable, clip),
    ("T1 cable-board", cable, board),
]
for name, a, b in t1_pairs:
    try:
        v = ivol(a, b)
    except Exception as e:
        v = -1.0; print("ERR", name, e)
    flag = "OK " if 0 <= v <= 2.0 else "***"
    if flag == "***": fails += 1
    print("%s %-22s %10.3f mm^3" % (flag, name, v))

def gate(name, ok, detail):
    global fails
    if not ok: fails += 1
    print("%s %-22s %s" % ("OK " if ok else "***", name, detail))

# the bracket's header opening, measured off the exported bracket at plate mid-height
_ps = section(brk, Plane.XY.offset(CP.BRK_BOT + 0.5))
_hy = (cb.min.Y + cb.max.Y) / 2
_holes = [w for f in _ps.faces() for w in f.inner_wires()
          if w.bounding_box().min.X < _hx < w.bounding_box().max.X and w.bounding_box().min.Y < _hy < w.bounding_box().max.Y]
assert len(_holes) == 1, "header opening not found in the bracket (%d candidates)" % len(_holes)
HO = _holes[0].bounding_box()
hb = house.bounding_box()
gate("T1 cutout-passthru", (hb.min.X-HO.min.X >= 1.0) and (HO.max.X-hb.max.X >= 1.0) and (HO.max.Y-hb.max.Y >= 1.0),
     "mated housing inside the bracket's header opening: X %.2f/%.2f, Y(rear) %.2f margins [needs >= 1.0]"
     % (hb.min.X-HO.min.X, HO.max.X-hb.max.X, HO.max.Y-hb.max.Y))
corr = HO.max.Y - HOUSE_REAR_Y
gate("T1 corridor-bend", corr >= BEND_R + WIRE_OD_FAT/2 + 0.5,
     "drop %.2f (housing rear %.2f -> opening rear edge %.2f) >= bend R%.1f + OD/2 + 0.5 = %.2f"
     % (corr, HOUSE_REAR_Y, HO.max.Y, BEND_R, BEND_R+WIRE_OD_FAT/2+0.5))
_under = brk.bounding_box().min.Z - _bt
gate("T1 under-bracket", _under >= WIRE_OD_FAT + 0.2,
     "board top Z%.2f -> bracket underside Z%.2f = %.2f for the run to J5 [needs >= %.1f]"
     % (_bt, brk.bounding_box().min.Z, _under, WIRE_OD_FAT + 0.2))
gate("T1 j5-headroom", CP.PART_Z - (14.30+2.95) >= 1.0,
     "J5 mated stack top Z%.2f vs parting Z%.1f = %.2f [needs >= 1.0]" % (14.30+2.95, CP.PART_Z, CP.PART_Z-(14.30+2.95)))

# ==== SCREEN (rev U): the glass seals to the lid; measured off the exported lid + bracket ================
_ts, _bs = top.solids()[0], brk.solids()[0]
_aa = CP.lcd_active_face().bounding_box()
_pz = CP.IZ1 + CP.SCR_POCKET_D
_c = _aa.center()
_inside  = [(_aa.min.X + 0.1, _c.Y), (_aa.max.X - 0.1, _c.Y), (_c.X, _aa.min.Y + 0.1), (_c.X, _aa.max.Y - 0.1)]
_outside = [(_aa.min.X - 0.1, _c.Y), (_aa.max.X + 0.1, _c.Y), (_c.X, _aa.min.Y - 0.1), (_c.X, _aa.max.Y + 0.1)]
gate("SCR opening = active",
     all(not _ts.is_inside(Vector(x, y, _pz + 0.05)) for x, y in _inside) and all(_ts.is_inside(Vector(x, y, _pz + 0.05)) for x, y in _outside),
     "lid opening at the glass is the %.2f x %.2f active area: open 0.1 inside every edge, solid 0.1 outside" % (_aa.size.X, _aa.size.Y))
_lb = lcd.bounding_box()
_fl = [z for z in (_pz - 0.3 + 0.01 * k for k in range(61)) if _ts.is_inside(Vector(_aa.min.X - 0.6, _c.Y, z))]
_floor = min(_fl) if _fl else float("nan")
gate("SCR bond line", abs((_floor - _lb.max.Z) - CP.SCR_SEAL_T) <= 0.02,
     "glass top Z%.2f -> lid pocket floor Z%.2f = %.2f (silicone bond line, want %.2f)" % (_lb.max.Z, _floor, _floor - _lb.max.Z, CP.SCR_SEAL_T))
_reg = CP.lcd_panel().distance_to(top)
gate("SCR glass registered", 0.05 <= _reg <= 0.15, "panel edge to the pocket wall %.3f (the 0.1 fit)" % _reg)
_mh, _mpcb = CP.lcd_mount_holes()
_r = CP.LCD_HOLE_D / 2 + 0.5                     # just outside each M2 hole: the pad must be solid there
gate("SCR bracket bears", all(_bs.is_inside(Vector(x + _r, y, _mpcb.min.Z - 0.05)) and _bs.is_inside(Vector(x, y, _mpcb.min.Z + 0.5))
                              for x, y in _mh) and brk.distance_to(lcd) < 0.01,
     "bracket pad solid under the PCB beside all 4 M2 holes (Z%.2f), a pin in each hole, touching the module" % _mpcb.min.Z)

print("RESULT:", "PASS" if fails == 0 else "FAIL (%d)" % fails)
