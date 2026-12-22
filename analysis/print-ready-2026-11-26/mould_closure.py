"""Closed-mould checks from the EXPORTED tooling STEPs only (nothing shared with the generators).

Keypad mould (keypad/mold/*.step, keypad local frame = cid_keypad_b123d.step's frame):
  1. cavity & core = 0        the halves close without fouling (index pegs clear their sockets)
  2. part & cavity = 0, part & core = 0   no mould material where the keypad has to be
                                (a pin or peg standing in the part deletes a feature)
  3. the halves meet on one plane, and the cast part spans it
Gasket mould (case/parametric/out/cid_gasket_mould.step, case frame):
  4. the pocket's outline = the base's parting land at the parting plane (outline, cavity edge and
     all 10 screw holes), read off cid_base.step
    py -3 mould_closure.py
"""
import os, sys
from build123d import import_step, section, Plane, Box, Pos, Align

CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
rd = lambda *p: import_step(os.path.join(CID, *p))
fails = 0


def gate(name, ok, detail):
    global fails
    fails += not ok
    print("%s %-28s %s" % ("OK " if ok else "***", name, detail))


def ivol(a, b):
    c = a & b
    return 0.0 if c is None else c.volume


cav, core, part = rd("keypad", "mold", "mold_cavity_b123d.step"), rd("keypad", "mold", "mold_core_b123d.step"), \
    rd("keypad", "models", "cid_keypad_b123d.step")
v = ivol(cav, core)
gate("keypad: cavity x core", v < 0.01, "%.4f mm^3 (halves close clean)" % v)
for nm, half in (("cavity", cav), ("core", core)):
    v = ivol(part, half)
    gate("keypad: part x " + nm, v < 0.01, "%.4f mm^3 of mould material inside the keypad (part vol %.1f)" % (v, part.volume))
zc, zk = cav.bounding_box().min.Z, core.bounding_box().max.Z
pb = part.bounding_box()
gate("keypad: parting plane", zc < zk and pb.min.Z < zc < pb.max.Z,
     "cavity bottom Z%.2f, part Z%.2f..%.2f (core rises to Z%.2f: index pegs + plunger core above the plane)"
     % (zc, pb.min.Z, pb.max.Z, zk))
# what the closed block leaves empty that is NOT the keypad: feed, vents, clamp bores, nut traps, port
cb, kb = cav.bounding_box(), core.bounding_box()
blk = Pos(min(cb.min.X, kb.min.X), min(cb.min.Y, kb.min.Y), kb.min.Z) * Box(
    max(cb.max.X, kb.max.X) - min(cb.min.X, kb.min.X), max(cb.max.Y, kb.max.Y) - min(cb.min.Y, kb.min.Y),
    cb.max.Z - kb.min.Z, align=(Align.MIN,) * 3)
empty = blk.volume - cav.volume - core.volume
print("    closed block %.1f cm^3: cavity %.1f + core %.1f + empty %.2f cm^3 (keypad %.2f + feed/vents/bores %.2f)"
      % (blk.volume / 1e3, cav.volume / 1e3, core.volume / 1e3, empty / 1e3, part.volume / 1e3, (empty - part.volume) / 1e3))

gm, base = rd("case", "parametric", "out", "cid_gasket_mould.step"), rd("case", "parametric", "out", "cid_base.step")
gb = gm.bounding_box()
flat = lambda shape, z: Pos(0, 0, -z) * section(shape, Plane.XY.offset(z))   # section, moved onto Z0
tray = flat(gm, gb.min.Z + 1.0)                                 # full tray outline (under the pocket)
pocket = tray - flat(gm, gb.max.Z - 0.5)                        # the pocket's footprint at mid-depth
PART_Z = 19.0
land = flat(base, PART_Z - 0.01)                                # base wall ring just under the parting face
over, bare = pocket - land, land - pocket                       # gasket off the land / land the gasket misses
gate("gasket: pocket vs base land", over.area < 0.5 and bare.area < 0.5,
     "pocket %.1f mm^2, land %.1f mm^2: gasket off the land %.2f, land uncovered %.2f mm^2; holes %d vs %d"
     % (pocket.area, land.area, over.area, bare.area,
        sum(len(f.inner_wires()) for f in pocket.faces()), sum(len(f.inner_wires()) for f in land.faces())))
for nm, d in (("off the land", over), ("land uncovered", bare)):
    for f in sorted(d.faces(), key=lambda f: -f.area)[:12]:
        b = f.bounding_box()
        print("      %s %.2f mm^2 at X %.2f..%.2f Y %.2f..%.2f" % (nm, f.area, b.min.X, b.max.X, b.min.Y, b.max.Y))
depth = gb.max.Z - max(z for z in (gb.min.Z + 0.01 * k for k in range(int(gb.size.Z * 100)))
                       if section(gm, Plane.XY.offset(z)).area > tray.area - 0.5)
gate("gasket: pocket depth", abs(depth - 1.0) < 0.02, "%.2f mm (gasket 1.0)" % depth)
print("RESULT:", "PASS" if fails == 0 else "FAIL (%d)" % fails)
sys.exit(1 if fails else 0)
