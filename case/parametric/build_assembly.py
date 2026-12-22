"""CID — combined COLORED assembly STEP (out/cid_assembly.step).

Every part in ONE file: the printed case parts (GREY plastic, opaque), the components (real colours),
all 26 screws (4 board + 2 laser-clip + 6 bracket + 10 clamshell M3 + 4 rear contact) + 10 heat-set inserts
(brass), the 4 rear contact ring lugs (tin) and the parting gasket (black). ONLY the laser pane is transparent.

Component placement mirrors verify_fits (the proven fit transforms); fasteners are keyed to cid_params
(KEY_BOSS / SCR_POST / SCREW_X·Y). Colours are written into the STEP (AP214 styled items), so it opens
coloured in any CAD viewer.

    python build_assembly.py     ->  out/cid_assembly.step
"""
import os
from cid_params import *   # build123d * + all constants + OUT + C/MN/MX + lcd_place

HERE = os.path.dirname(os.path.abspath(__file__))
HW   = os.path.normpath(os.path.join(HERE, "..", "hardware"))
KPD  = os.path.normpath(os.path.join(HERE, "..", "..", "keypad", "models"))
import sys as _sys; _sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "keypad"))); import keypad_params as KP   # single source for the keypad OFFSET (so the +4 scoot can't drift the overlay/screws here)
def rd_out(n): return import_step(os.path.join(OUT, n + ".step"))
def rd_hw(n):  return import_step(os.path.join(HW, n))

GREY, BRASS, BLACK = (0.72, 0.72, 0.76), (0.85, 0.63, 0.14), (0.10, 0.10, 0.10)
parts = []
def add(shape, rgb, name, alpha=None):
    shape.color = Color(*rgb, alpha) if alpha is not None else Color(*rgb)
    shape.label = name
    parts.append(shape); return shape

# --- printed parts: GREY plastic, OPAQUE ---
for n in ("cid_base", "cid_top", "cid_laser_clip", "cid_bracket"):
    add(rd_out(n), GREY, n)

# --- components: real colours, OPAQUE (verify_fits transforms) ---
_board = add(Pos(-96, 215, 13.2) * rd_hw("main-board3.step"), (0.10, 0.35, 0.12), "main_board")
add(Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * rd_hw("GM-NM103450-PCB-filler.stp")), (0.15, 0.15, 0.60), "battery")
add(laser_module(), (0.65, 0.12, 0.12), "laser_M88B")
add(lcd_module(), (0.06, 0.06, 0.07), "LCD_2in")
add(Pos(KP.OFFSET_X, KP.OFFSET_Y, KP.OFFSET_Z) * import_step(os.path.join(KPD, "cid_keypad_b123d.step")), (0.88, 0.45, 0.10), "keypad_silicone")   # (4, 66, 26.5) sourced from KP
add(contact_pcb(), (0.12, 0.55, 0.15), "contact_pcb")

# --- laser window: the ONLY transparent part ---
add(Pos(6, -0.5, 0.2) * Box(31, 1.5, 15.6, align=(MN, MN, MN)), (0.60, 0.80, 0.90), "laser_pane", 0.30)

# --- parting gasket: BLACK ---
add(extrude(Pos(0, 0, PART_Z) * gasket_2d(), amount=GASKET_T), BLACK, "parting_gasket")

# --- fasteners: BRASS (positions keyed to cid_params) ---
def pan_screw(d, L, dk, k):
    """Pan-head machine screw stand-in (the NACX M2.5x8 has no vendor CAD): bearing face at z=0, head +Z, shank -Z."""
    return Cylinder(dk/2, k, align=(C, C, MN)) + Cylinder(d/2, L, align=(C, C, MX))
_m25 = pan_screw(2.5, M25_L, M25_HEAD_D, 1.75)            # ISO 7045 M2.5 max head
_m3h = rd_hw("96741A122_M3x12_brass_pan_phillips.step")
_m3  = _m3h + Pos(0, 0, -17.2) * Cylinder(1.5, 10, align=(C, C, MN))
def place(model, mode, x, y, z):
    s = model
    if   mode == "up":   s = Rotation(180, 0, 0) * s
    elif mode == "rear": s = Rotation(-90, 0, 0) * s
    return Pos(x, y, z) * s
_si = 0
def scr(model, mode, pts, z):
    global _si
    for (x, y) in pts: add(place(model, mode, x, y, z), BRASS, "screw%02d" % _si); _si += 1
_pcb_top = max(_board.solids(), key=lambda s: s.bounding_box().size.X * s.bounding_box().size.Y).bounding_box().max.Z
scr(_m25, "dn", [(7.2, 110.9), (34.8, 110.5), (7.2, 54.9), (34.4, 54.7)], _pcb_top)   # board standoffs, heads on the PCB
scr(_m25, "dn", [(bx, (CLBY0 + CLBY1)/2) for bx in (BXL, BXR)], SEAT_Z + 2.0)          # laser clip, heads on the bar
scr(_m25, "up", KEY_BOSS + SCR_POST, BRK_BOT)                                          # bracket: 6 lid screws, heads on its underside
scr(_m3, "up", [(x, y) for x in SCREW_X for y in SCREW_Y], 6.7)                  # 10x clamshell M3
for _i, (x, z) in enumerate(CHG_PTS):                                                   # rear contact screws: ends flush in the rear face
    add(Pos(x, OY1 - M25_L, z) * (Rotation(90, 0, 0) * _m25), BRASS, "contact_screw%d" % _i)
    add(chg_lug(x, z), (0.75, 0.76, 0.78), "contact_lug%d" % _i)   # Keystone 4004, tin-plated brass
_insm = Rotation(90, 0, 0) * rd_hw("94459A140_M3_brass_heatset.step")
_bb = _insm.bounding_box(); _insm = Pos(-(_bb.min.X + _bb.max.X) / 2, -(_bb.min.Y + _bb.max.Y) / 2, -_bb.min.Z) * _insm
for _i, (x, y) in enumerate([(x, y) for x in SCREW_X for y in SCREW_Y]):
    add(Pos(x, y, 19.0) * _insm, (0.80, 0.62, 0.28), "insert%02d" % _i)

asm = Compound(children=parts)
bb = asm.bounding_box()
print("assembly: %d parts   bbox X %.1f..%.1f Y %.1f..%.1f Z %.1f..%.1f" %
      (len(parts), bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z))
_p = os.path.join(OUT, "cid_assembly.step")
export_step(asm, _p)
print("wrote", _p)
