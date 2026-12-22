"""
CID case — PARTING GASKET MOULD (cid_gasket_mould.step).  Open-face tray: the gasket is a GASKET_T
deep pocket shaped exactly like cid_params.gasket_2d() (the parting land minus the 10 screw holes),
so the cast gasket cannot drift from the shell.  The screw holes are pins standing in the pocket.

Cast it from the keypad's shot-2 body silicone mix (same pour session): overfill the pocket, screed
flush with the tray top, cure.  The tray top is the depth reference, so the thickness is the
pocket depth wherever the screed rides on the tray.

PRINT: pocket face UP, ABS/ASA, 0.10 mm layers (GASKET_T is then a whole number of layers), ironing
on top surfaces — the pocket floor is a gasket sealing face.
"""
from cid_params import *
from cid_params import _outline     # private, so * skips it

TRAY_FLOOR = 4.0     # under the pocket — stiff enough that the tray stays flat under a screed
TRAY_MARGIN = 6.0    # land round the gasket outline for the screed to ride on

tray = extrude(offset(_outline(), TRAY_MARGIN), amount=TRAY_FLOOR + GASKET_T)
mould = tray - extrude(Pos(0, 0, TRAY_FLOOR) * gasket_2d(), amount=GASKET_T)

# the pocket must be exactly the gasket: one GASKET_T-deep cut of gasket_2d's area
assert abs((tray.volume - mould.volume) - gasket_2d().area * GASKET_T) < 1e-3 * tray.volume, \
    "gasket pocket volume != gasket_2d area x GASKET_T"

finish("cid_gasket_mould", mould, print_up=(0, 0, 1))   # pocket face UP
print("gasket pour: %.2f cm^3 of silicone (mix ~2x for cup + screed losses)"
      % (gasket_2d().area * GASKET_T / 1000))
