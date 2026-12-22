"""Every cable in the CID case drawn as a tube on the current models: J1 (four rear-contact wires), J3 (laser),
J4 (keypad), J5 (display), BT1 (battery). Prints each run's length and every part it passes through, and
renders the routes. The harness ymls in main-board/wiring/ take their lengths from this output (routes.txt).

Ends:
  - board connectors: footprint placements and pads in main-board/main-board.kicad_pcb (case X = x - 96,
    case Y = 215 - y); the mouth is on the mounting-pad side, 2.575 from the centre; the SHR plug's back is
    4.4 past the mouth; the plug's wire axis sits at board top + 1.45 (Z 16.25).
  - J1: the 4004 tab holes on the contact screws (cid_params.chg_lug, key4004.TAB_C).
  - J4: the contact PCB's J4 lands (keypad/board/contact-pcb, J4 at (14, 44), pads 2 mm pitch, B.Cu) in the
    case frame of keypad_params (X = 7 + x, Y = 72.8 + 47 - y).
  - J5: the mated PHR-8 on the display module (verify_fits: X 12.1..29.9, Y ..17.95, Z 18.7..24.3).
  - J3: the farthest of the M88B's rear solder pads (M88_PAD_* below), on each long edge the manual's views allow.
  - BT1: the pack's front end (the pack fits either way round, so its lead end goes forward, toward BT1); the
    lead's exit is not in the pack model or on PowerStream's page. The pocket's front wall is open only over
    X 14..28 (bt1_probe.py), so the lead must leave within that gap: routed from the end's centre and from the
    gap's edge farther from BT1.
    py -3 routes.py      (b123d venv)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
PAR = os.path.join(ROOT, "case", "parametric")
sys.path[:0] = [ROOT, PAR]
from cid_params import *  # noqa: E402,F403
import cid_params as CP  # noqa: E402
from render3d import render  # noqa: E402

PLUG_Z = 13.2 + 1.6 + 1.45          # board top + SH plug wire axis
WIRE_R = 0.3                        # 28 AWG PTFE, OD ~0.6


def mouth(cx, cy, mx, my):
    """Back of a mated SHR plug: 4.4 past the mouth, the mouth 2.575 from the footprint centre toward the MP pads."""
    d = math.hypot(mx - cx, my - cy)
    ux, uy = (mx - cx) / d, (my - cy) / d
    return (cx + ux * (2.575 + 4.4), cy + uy * (2.575 + 4.4), PLUG_Z)


# footprint centre and mounting-pad average, case frame (main-board.kicad_pcb)
J1E = mouth(32.38, 73.68, 34.25, 73.68)
J3E = mouth(9.52, 62.92, 7.64, 62.92)
J4E = mouth(31.34, 87.66, 33.22, 87.66)
J5E = mouth(31.36, 98.79, 33.24, 98.79)
BT1E = mouth(17.81, 58.49, 17.81, 56.62)
MAGS = {"U1": (20.93, 81.94, 14.8), "U2": (21.0, 110.0, 14.8)}   # MMC5983MA magnetometers, board top (main-board.kicad_pcb)

# M88B pad row (manual fig. 3-1, 25.0 mm body = 570 px at 300 dpi): 8 pads 12.7..23.1 mm from one long edge, 1.0 mm
# in from the rear edge, on the PCB face (top of the placed PCB, Z 11.5). The manual's two views disagree on which
# long edge, so both are routed from the pad farthest from J3; the cut length covers the longer.
_las = CP.laser_module().bounding_box()
M88_PAD_LO = _las.max.X - 0.5 - 12.7          # pads on the low-X half: farthest pad
M88_PAD_HI = _las.min.X + 0.5 + 23.1          # pads on the high-X half: farthest pad
M88_PAD_Y, M88_PAD_Z = _las.max.Y - 1.0, 11.5 + WIRE_R + 0.1


def tab_hole(x, z):
    """Centre of the 4004 tab's wire hole on the contact screw at (x, z), case frame."""
    p = (chg_lug(x, z).location * Pos(0, 0, 0)).position   # lug origin = ring hole centre on the boss
    up = 1 if z > CHG_Z else -1
    return (x, p.Y - (LUG.TAB_C - LUG.BEND_R), z + up * (LUG.BEND_R + LUG.G / 2))


routes = {}
for name, (x, z) in zip(CHG_PINS, CHG_PTS):
    h = tab_hole(x, z)
    s = (x, h[1], h[2] + 0.6)                            # leaves the tab on its top face
    routes["J1 " + name] = [s, (x, h[1] - 4.0, 11.6), (21.0, 116.5, 11.6), (37.0, 74.6, 11.6), (41.0, 73.7, 11.6),
                            (41.0, 73.7, PLUG_Z), J1E]
routes["J5 display"] = [(21.0, 17.95, 21.5), (21.0, 21.0, 19.85), (40.0, 21.0, 19.85), (40.0, J5E[1], 19.85),
                        (40.0, J5E[1], PLUG_Z), J5E]   # out to the right-hand gap, then back along it: clear of U1/U2
for n in range(1, 7):
    px = 7.0 + 14.0 + (2 * n - 7)
    routes["J4 pin %d" % n] = [(px, 75.8, 21.5), (px, 75.8, 20.2), (40.0, 75.8, 20.2), (40.0, 75.8, PLUG_Z),
                               (40.0, J4E[1], PLUG_Z), J4E]   # down off the land, then under the bracket's clamp ring
for side, px in (("lo-X", M88_PAD_LO), ("hi-X", M88_PAD_HI)):
    routes["J3 laser " + side] = [(px, M88_PAD_Y, M88_PAD_Z), (px, 49.6, M88_PAD_Z), (px, 49.6, PLUG_Z),
                                  (1.8, 49.6, PLUG_Z), (1.8, J3E[1], PLUG_Z), J3E]
routes["BT1 lead centre"] = [(20.9, 57.0, 5.0), (BT1E[0], 50.2, 5.0), (BT1E[0], 50.2, PLUG_Z), BT1E]
routes["BT1 lead gap edge"] = [(27.0, 57.0, 5.0), (BT1E[0], 50.2, 5.0), (BT1E[0], 50.2, PLUG_Z), BT1E]


def seg_dist(p, a, b):
    """Distance from point p to segment ab."""
    ab = [b[i] - a[i] for i in range(3)]
    t = max(0.0, min(1.0, sum((p[i] - a[i]) * ab[i] for i in range(3)) / (sum(c * c for c in ab) or 1.0)))
    return math.dist(p, [a[i] + t * ab[i] for i in range(3)])


def tube(pts, r):
    t = None
    for a, b in zip(pts, pts[1:]):
        d = Vector(*b) - Vector(*a)
        seg = Plane(origin=a, z_dir=d) * Cylinder(r, d.length, align=(C, C, MN)) + Pos(*b) * Sphere(r)
        t = seg if t is None else t + seg
    return t


base = import_step(os.path.join(PAR, "out", "cid_base.step"))
top = import_step(os.path.join(PAR, "out", "cid_top.step"))
brk = import_step(os.path.join(PAR, "out", "cid_bracket.step"))
board = Pos(-96, 215, 13.2) * import_step(os.path.join(ROOT, "case", "hardware", "main-board3.step"))
bat = Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * import_step(os.path.join(ROOT, "case", "hardware", "GM-NM103450-PCB-filler.stp")))
las, lcd, cpcb = CP.laser_module(), CP.lcd_module(), CP.contact_pcb()
_scr = (Cylinder(2.5 / 2, M25_L, rotation=(-90, 0, 0), align=(C, C, MN))
        + Cylinder(M25_HEAD_D / 2, 1.75, rotation=(90, 0, 0), align=(C, C, MN)))
contacts = [Pos(x, OY1 - M25_L, z) * _scr for x, z in CHG_PTS] + [chg_lug(x, z) for x, z in CHG_PTS]
obstacles = {"base": base, "top": top, "bracket": brk, "board": board, "battery": bat, "laser": las, "LCD": lcd,
             "contact PCB": cpcb, "contact screws/lugs": Compound(contacts)}

lines, hits = [], 0
for name, pts in routes.items():
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    t = tube(pts, WIRE_R) - Pos(*pts[0]) * Sphere(1.5) - Pos(*pts[-1]) * Sphere(1.5)   # the ends sit on their parts
    bad = []
    for on, o in obstacles.items():
        hit = [s & u for s in t.solids() for u in (o.solids() or [o])]
        hit = [h for h in hit if h is not None and h.volume > 0.001]
        v = sum(h.volume for h in hit)
        if v > 0.01:
            b = Compound(hit).bounding_box()
            bad.append("%s %.2f mm^3 at X%.1f..%.1f Y%.1f..%.1f Z%.1f..%.1f"
                       % (on, v, b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z))
    hits += bool(bad)
    mag = "  ".join("%s %.1f" % (u, min(seg_dist(m, a, b) for a, b in zip(pts, pts[1:]))) for u, m in MAGS.items())
    lines.append("%-14s %6.1f mm  %s  (to %s mm)" % (name, length, "clear" if not bad else "THROUGH " + ", ".join(bad), mag))
print("\n".join(lines))
open(os.path.join(HERE, "routes.txt"), "w").write("\n".join(lines) + "\n")

cols = {"J1": "#e0261b", "J3": "#7a2fd0", "J4": "#1f9e4a", "J5": "#1f4fa8", "BT": "#e08a00"}
parts = [(base, "#b8b8b8"), (bat, "#c9a227", 0.5), (board, "#3c8a4a", 0.35), (las, "#555555", 0.6), (lcd, "#1f4fa8", 0.35),
         (cpcb, "#2a7a2a", 0.35)] + [(c, "#c9a227") for c in contacts] + [(tube(p, 0.45), cols[n[:2]]) for n, p in routes.items()]
render(parts, os.path.join(ROOT, "main-board", "harness-routes.png"), view="iso", clip=("z", 24.0, -1))
render(parts, os.path.join(HERE, "routes-top.png"), view="top", clip=("z", 24.0, -1))
render(parts, os.path.join(HERE, "routes-right.png"), view="right", clip=("x", 30.0))
assert not hits, "%d route(s) pass through a part" % hits
print("routes clear; harness-routes.png written")
