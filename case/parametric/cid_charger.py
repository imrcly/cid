"""
CID case — CHARGING CLIP (cid_charger.step), modelled in the case frame.

A sleeve slides over the rear end of the closed case until its end face seats on the rear face. Four
Mill-Max 0868-0 spring pins in the end face then press their plungers, at mid stroke, onto the ends of the
four brass contact screws in the rear wall (CHG_* in cid_params). Two snap arms in the bottom wall drop
their bumps into the rear pair of bottom screw counterbores and hold the end face on the rear face; a 40 deg
hold face lets a firm pull take the clip off. An Adafruit 4090 USB-C breakout (5.1 k CC pull-downs on
board) sits in a bay behind the pins, its socket flush in the back face. The lanyard cord runs in a
groove across the lower-left corner of the end face and out of a slot along the left wall.

PRINT: back face DOWN (print_up -Y). Every opening runs straight through in the print direction.
ASSEMBLY: solder the pins' cups to the breakout pads (VBUS, D-, D+, GND), feed the breakout into the bay
from the back and each pin into its bore from the front until its collar seats, then pot the shaft and
bay from the back, keeping the socket mouth clear, and wick epoxy round each pin's sleeve in its bore.
"""
import math
from cid_params import *

BO_W, BO_D = 20.32, 13.97            # Adafruit 4090 PCB, X x Y (case/hardware/Adafruit-4090.step)
BO_Z0, BO_Z1 = 0.0, 4.77             # PCB underside to socket top, board frame (same STEP)
BO_SOCK_Z = (0.57 + 4.77) / 2        # socket centre above the PCB underside (same STEP)
BAY_CLR = 0.15                       # bay round the breakout (potted)
FLOOR_T = 2.0                        # bore floor the pin collars seat on
ROOF_DEG = 40.0                      # wiring shaft's gable roof off the print axis (under 45: no support)

SL_X0, SL_X1 = OX0 - CHG_CLR, OX1 + CHG_CLR          # sleeve inner faces
SL_Z0, SL_Z1 = OZ0 - CHG_CLR, OZ1 + CHG_CLR
SL_R = EDGE_R + CHG_CLR
W = CLIP_WALL

Y_FACE = OY1                                          # end face, seated on the rear face
PIN_Y = Y_FACE + MM.PISTON_PROUD - CHG_COMP           # pin sleeve top (plunger exit)
SEAT_Y = PIN_Y + MM.SLEEVE_L + MM.COLLAR_T            # collar back face = bore floor
CUP_Y1 = SEAT_Y + MM.TAIL_L                           # cup ends
BORE_D = MM.COLLAR_D + 2 * CHG_CLR                    # pin bore from the end face
TAIL_HOLE_D = MM.TAIL_D + 2 * CHG_CLR                 # through the floor for the solder cup
SH_Y0 = SEAT_Y + FLOOR_T                              # wiring shaft behind the floor
_xs, _zs = [p[0] for p in CHG_PTS], [p[1] for p in CHG_PTS]
BAY_HW = BO_W / 2 + BAY_CLR
SH_HW = max((max(_xs) - CHG_X) + TAIL_HOLE_D / 2 + 1.0, BAY_HW)   # shaft spans all four cups and the bay
SQ_Z0, SQ_Z1 = min(_zs) - TAIL_HOLE_D / 2, max(_zs) + TAIL_HOLE_D / 2   # cup holes' Z span
BO_Z = CHG_Z - BO_SOCK_Z                              # PCB underside: socket on the square's centre
BAY_Z0, BAY_Z1 = BO_Z + BO_Z0 - BAY_CLR, BO_Z + BO_Z1 + BAY_CLR
SH_Z0, SH_Z1 = min(BAY_Z0, SQ_Z0) - 0.5, max(BAY_Z1, SQ_Z1) + 0.5
SH_FULL_Y = SH_Y0 + max(CHG_Z - SH_Z0, SH_Z1 - CHG_Z) / math.tan(math.radians(ROOF_DEG))   # gable from the square's centre line
BAY_Y0 = max(CUP_Y1 + 0.6, SH_FULL_Y + 0.5)           # breakout front edge: past the cups and the gable
Y_BACK = BAY_Y0 + BO_D                                # back face = socket mouth plane
assert SH_HW >= BAY_HW and SH_FULL_Y < BAY_Y0, "shaft must be wider than the bay and reach full height ahead of it"


def rbox(x0, y0, z0, x1, y1, z1, r):
    """Box with its four Y-parallel edges rounded (the case's XZ section)."""
    return fillet(box(x0, y0, z0, x1, y1, z1).edges().filter_by(Axis.Y), r)


def yz_prism(pts, x0, width):
    """Polygon given as (Y, Z) points, extruded from x0 along +X by width."""
    return extrude(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*pts, align=None), width)


def y_bore(x, z, d, y0, y1):
    """Round hole along +Y from y0 to y1."""
    return Pos(x, y0, z) * Cylinder(d / 2, y1 - y0, rotation=(-90, 0, 0), align=(Align.CENTER, Align.CENTER, Align.MIN))


# --- body: sleeve + end block, one rounded section --------------------------------------------------
clip = rbox(SL_X0 - W, CLIP_OPEN_Y, SL_Z0 - W, SL_X1 + W, Y_BACK, SL_Z1 + W, SL_R + W)
clip = clip - rbox(SL_X0, CLIP_OPEN_Y - 1.0, SL_Z0, SL_X1, Y_FACE, SL_Z1, SL_R)
clip = clip - box(2.0, CLIP_OPEN_Y - 1.0, SL_Z1 - 0.5, 40.0, CLIP_TOP_Y, SL_Z1 + W + 1.0)   # top wall clear of the keypad lap

# --- spring pins: a bore each from the end face to the collar seat, cup holes, wiring shaft, breakout bay --
for x, z in CHG_PTS:
    clip = clip - y_bore(x, z, BORE_D, Y_FACE - 1.0, SEAT_Y) - y_bore(x, z, TAIL_HOLE_D, SEAT_Y - 0.01, SH_FULL_Y + 0.01)
clip = clip - loft([Pos(CHG_X, SH_Y0 - 0.1, CHG_Z) * (Rotation(90, 0, 0) * Rectangle(2 * SH_HW, 0.2)),
                    Pos(CHG_X, SH_FULL_Y, (SH_Z0 + SH_Z1) / 2) * (Rotation(90, 0, 0) * Rectangle(2 * SH_HW, SH_Z1 - SH_Z0))])
clip = clip - box(CHG_X - SH_HW, SH_FULL_Y - 0.01, SH_Z0, CHG_X + SH_HW, BAY_Y0 + 0.01, SH_Z1)
clip = clip - box(CHG_X - BAY_HW, BAY_Y0, BAY_Z0, CHG_X + BAY_HW, Y_BACK + 1.0, BAY_Z1)

# --- snap arms: U-slots through the bottom wall, taper on the outside, bump on the inside -----------
_cb_r = CB_D / 2
for sx in SCREW_X:
    a0, a1 = sx - CLIP_ARM_W / 2, sx + CLIP_ARM_W / 2
    clip = clip - (box(a0 - CLIP_ARM_SLOT, CLIP_OPEN_Y - 1.0, SL_Z0 - W - 1.0, a1 + CLIP_ARM_SLOT, Y_FACE, SL_Z0 + 0.5)
                   - box(a0, CLIP_OPEN_Y - 2.0, SL_Z0 - W - 2.0, a1, Y_FACE + 1.0, SL_Z0 + 1.0))
    clip = clip - yz_prism([(CLIP_OPEN_Y - 1.0, SL_Z0 - W - 1.0), (Y_FACE, SL_Z0 - W - 1.0), (Y_FACE, SL_Z0 - W),
                            (CLIP_OPEN_Y, SL_Z0 - CLIP_ARM_TIP_T), (CLIP_OPEN_Y - 1.0, SL_Z0 - CLIP_ARM_TIP_T)],
                           a0 - 0.1, CLIP_ARM_W + 0.2)
    # bump: 30 deg lead-in toward the open end, hold face bearing on the counterbore's rear wall
    _th = math.tan(math.radians(CLIP_HOLD_DEG))
    _yw = SCREW_Y[-1] + (_cb_r ** 2 - (CLIP_BUMP_W / 2) ** 2) ** 0.5     # rear wall at the bump's edges
    _yd = _yw + CLIP_PRELOAD + (OZ0 - SL_Z0) / _th                        # hold-face foot on the arm
    _yc = _yd - CLIP_BUMP_H / _th
    _yb = _yc - 1.5
    _ya = _yb - CLIP_BUMP_H / math.tan(math.radians(30))
    assert _ya - (OZ0 - SL_Z0) / math.tan(math.radians(30)) > SCREW_Y[-1] - (_cb_r ** 2 - (CLIP_BUMP_W / 2) ** 2) ** 0.5, \
        "bump lead-in lands outside the counterbore"
    _bump = yz_prism([(_ya, SL_Z0 - 0.2), (_yd + 0.2, SL_Z0 - 0.2), (_yd, SL_Z0), (_yc, SL_Z0 + CLIP_BUMP_H),
                      (_yb, SL_Z0 + CLIP_BUMP_H), (_ya, SL_Z0)], sx - CLIP_BUMP_W / 2, CLIP_BUMP_W)
    _bb = _bump.bounding_box()
    assert abs(_bb.min.Y - _ya) < 1e-6 and abs(_bb.max.Z - (SL_Z0 + CLIP_BUMP_H)) < 1e-6 and abs(_bb.center().X - sx) < 1e-6, _bb
    clip = clip + _bump

# --- lanyard cord: slot along the left wall, groove across the end face's lower-left corner --------
_lan_rear_x = LAN_AX_PT[0] + (OY1 - LAN_AX_PT[1])                        # tunnel axis meets the rear face
_groove_x1 = min(_xs) - BORE_D / 2 - 0.8                                  # stops short of the pin bores
assert _groove_x1 > _lan_rear_x, "cord groove must reach past the tunnel's rear exit"
clip = clip - box(SL_X0 - W - 1.0, CLIP_OPEN_Y - 1.0, CLIP_CORD_Z[0], SL_X0 + 0.01, Y_FACE + 0.01, CLIP_CORD_Z[1])
clip = clip - box(SL_X0 - W - 1.0, Y_FACE - 0.01, CLIP_CORD_Z[0], _groove_x1, Y_FACE + 2.5, CLIP_CORD_Z[1])

print("cid_charger: end face Y%.2f, pin sleeves Y%.2f, collar seats Y%.2f, back Y%.2f, plungers %.2f mm in, %.1f N on the case"
      % (Y_FACE, PIN_Y, SEAT_Y, Y_BACK, CHG_COMP, CHG_N * MM.FORCE_MID_G * 9.81e-3))
finish("cid_charger", clip, print_up=(0, -1, 0))
