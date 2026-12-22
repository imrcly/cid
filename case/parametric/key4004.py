"""Keystone 4004 solder terminal lug: tin-plated brass, 0.41 thick, for a #4 stud (fits M2.5), modelled from the
catalog drawing (reference/4004.pdf, Keystone catalog page 79) with its tab bent 90 deg just past the ring, the
way it sits under a rear contact screw head.

Drawing: .250 [6.4] wide at the ring, hole .136 (the bracket prints [3.0]; .136 in is 3.45 mm and the drawing
measures ~3.4, so the inch value is used), tab hole .093 [2.36] at .312 [7.9] from the hole centre, tab end
.080 [2.03] radius, .515 [13.1] overall, material .016 [.41] brass, tin plate.

Local frame: flat lug in the XY plane, hole centre at the origin, seat face z=0, the screw head on the +Z side.
The tab beyond BEND_R is bent toward +Z, over the head.
"""
from build123d import Align, Axis, Box, Circle, Cylinder, Pos, extrude, make_hull

A = 6.4                      # ring width (the drawing's .250)
F = 3.45                     # hole (.136 in)
G = 0.41                     # thickness (.016 in)
TAB_C, TAB_R, TAB_D = 7.9, 2.03, 2.36   # tab hole centre from the hole, tab end radius, tab (wire) hole
BEND_R = A / 2 + 0.5         # the tab is bent here, 0.5 past the ring
REACH = TAB_C + TAB_R - BEND_R          # seat face to the bent tab's end, along the screw axis
TOP = BEND_R                 # hole centre to the bent tab's outer face, across the screw axis

_MN = (Align.CENTER, Align.CENTER, Align.MIN)


def flat():
    outline = make_hull(Circle(A / 2).edges() + (Pos(0, TAB_C) * Circle(TAB_R)).edges())
    part = extrude(outline, G)
    return part - Cylinder(F / 2, G + 1, align=_MN) - Pos(0, TAB_C, 0) * Cylinder(TAB_D / 2, G + 1, align=_MN)


def bent():
    lug = flat()
    ring = lug & (Pos(0, BEND_R - 50, 0) * Box(50, 100, 10, align=(Align.CENTER, Align.CENTER, Align.CENTER)))
    tab = lug & (Pos(0, BEND_R + 50, 0) * Box(50, 100, 10, align=(Align.CENTER, Align.CENTER, Align.CENTER)))
    tab = tab.rotate(Axis((0, BEND_R, 0), (1, 0, 0)), 90)     # +Y run -> +Z, the tab now just inside the bend line
    w = (lug & (Pos(0, BEND_R, 0) * Box(50, 0.01, 10))).bounding_box().size.X   # lug width at the bend
    corner = Pos(0, BEND_R - G / 2, G / 2) * Box(w, G, G)       # fills the bend
    return ring + tab + corner


if __name__ == "__main__":
    fb = flat().bounding_box()
    assert abs(fb.size.Y - (A / 2 + TAB_C + TAB_R)) < 1e-6 and abs(fb.size.X - A) < 1e-6, fb
    assert abs(A / 2 + TAB_C + TAB_R - 13.1) < 0.05, "drawing .515 [13.1] overall"
    bb = bent().bounding_box()
    assert abs(bb.max.Z - REACH) < 1e-6 and abs(bb.max.Y - TOP) < 1e-6, bb
    print("4004 bent: reach %.2f along the screw, %.2f across, %.1f wide" % (bb.max.Z, bb.max.Y, bb.size.X))
