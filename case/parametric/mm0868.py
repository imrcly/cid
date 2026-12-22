"""Mill-Max 0868-0-15-20-82-14-11-0 long-stroke spring-loaded pin with solder cup, modelled from the catalog
drawing (reference/0868-0-15-20-82-14-11-0.pdf, catalog p. 28.1).

Local frame: origin at the sleeve top (where the plunger leaves the sleeve), +Z out along the plunger, the
collar and solder cup toward -Z. The sleeve is drawn at the knurl's diameter over its whole length (the knurl's
own length is not dimensioned), so a bore cut from this model clears the real pin.
"""
from build123d import Align, Cylinder, Pos

PISTON_D = 1.27      # plunger
PISTON_PROUD = 2.29  # plunger above the sleeve top at rest = max stroke
PISTON_MID = 1.14    # rated mid stroke
SLEEVE_D = 2.54      # knurl (the sleeve itself is 2.39)
COLLAR_D, COLLAR_T = 3.18, 0.76
SLEEVE_L = 12.95 - 6.05 - COLLAR_T   # sleeve top to the collar's top face (12,95 and 6,05 from the cup end)
TAIL_D, TAIL_L = 2.21, 6.05          # solder-cup tail below the collar
CUP_HOLE_D = 1.70
FORCE_MID_G, FORCE_INIT_G = 120, 25  # grams per pin (catalog p. 28.1)

_A = (Align.CENTER, Align.CENTER, Align.MAX)


def pin(compression=0.0):
    """compression: plunger travel from rest, 0 .. PISTON_PROUD."""
    assert 0.0 <= compression <= PISTON_PROUD, "plunger travel %.2f outside 0..%.2f" % (compression, PISTON_PROUD)
    part = Cylinder(SLEEVE_D / 2, SLEEVE_L, align=_A)
    part = part.fuse(Pos(0, 0, -SLEEVE_L) * Cylinder(COLLAR_D / 2, COLLAR_T, align=_A))
    part = part.fuse(Pos(0, 0, -SLEEVE_L - COLLAR_T) * Cylinder(TAIL_D / 2, TAIL_L, align=_A))
    return part.fuse(Pos(0, 0, -0.1) * Cylinder(PISTON_D / 2, PISTON_PROUD - compression + 0.1,
                                                 align=(Align.CENTER, Align.CENTER, Align.MIN)))


if __name__ == "__main__":
    bb = pin().bounding_box()
    assert abs(bb.size.Z - 15.24) < 1e-6 and abs(bb.size.X - COLLAR_D) < 1e-6, bb   # overall 15,24; widest = collar
    print("0868-0 pin: %.2f long, %.2f wide" % (bb.size.Z, bb.size.X))
