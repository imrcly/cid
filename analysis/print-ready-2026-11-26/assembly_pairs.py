"""Every-pair interference over the exported out/cid_assembly.step, at the REAL closed stack.

verify_fits checks the case against the components with the two halves modelled touching; it never sees the
22 screws, 10 inserts, the parting gasket or the seated USB-C connector. This reads the assembly file
build_assembly wrote, lifts the whole lid group (lid, bracket, LCD, keypad, contact PCB, inserts, bracket
screws) by the clamped gasket thickness, and intersects every pair whose bounding boxes touch, solid by
solid (build123d's compound & compound returns phantom volume).

Every non-zero pair must match an EXPECTED rule (its physical reason and a ceiling), or the run fails.
    py -3 assembly_pairs.py
"""
import os, re, sys, itertools
CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(CID, "case", "parametric"))
import cid_params as CP
from build123d import import_step, Pos

STEP = os.path.join(CID, "case", "parametric", "out", "cid_assembly.step")
ZERO = 0.01                          # mm^3: below this a pair is touching, not overlapping
SQUEEZE = 0.25                       # gasket compression at spec torque (cid_params: ~25 % squeeze)
LID_DZ = CP.GASKET_T * (1 - SQUEEZE)   # 0.75: lid parting face above the base parting face when clamped
LID = {"cid_top", "cid_bracket", "LCD_2in", "keypad_silicone", "contact_pcb"}

rib = CP.parting_rib_2d().area * CP.PRIB_H
squeeze = CP.gasket_2d().area * CP.GASKET_T * SQUEEZE
EXPECTED = [   # (part A regex, part B regex, ceiling mm^3, reason) — names sorted, A < B
    (r"battery", r"cid_base", 10.0, "battery STEP's bottom face ~5 um below the floor (floor-contact sliver)"),
    (r"cid_base", r"laser_M88B", 3.0, "printed spring nub + hook preload on the laser head (verify_fits: 0.5..3)"),
    (r"cid_base", r"parting_gasket", rib * 1.05, "parting rib biting the gasket (rib area x PRIB_H)"),
    (r"cid_top", r"parting_gasket", squeeze * 1.05, "lid parting face squeezing the gasket 25 %"),
    (r"insert\(", r"parting_gasket", 1.0, "flush insert face squeezing the gasket ring round its screw hole"),
    (r"cid_top", r"insert\(", 4.0, "heat-set insert knurl displacing the O4.3 pocket wall"),
    (r"cid_base", r"screw\(", 8.0, "M2.5 self-tapping into a board-standoff / clip-boss pilot"),
    (r"cid_top", r"screw\(", 8.0, "M2.5 self-tapping into a lid post (bracket screws)"),
    (r"m11_nut", r"usbc_connector", 15.0, "printed M11 nut thread on the connector barrel"),
    (r"cid_base", r"usbc_connector", 10.0, "vendor usbport.stp barrel reaches 5.10 from the axis where the caliper "
                                          "puts its flats (9.15 AF); the keyed hole follows the caliper"),
]

def closed_stack():
    """{name: placed part} for the 46 assembly parts, the lid group raised LID_DZ onto the clamped gasket."""
    asm = import_step(STEP)
    # repeated screws/inserts are one STEP product placed many times, so they import with one shared label:
    # name each by its kind and the XY of its axis instead
    parts = {}
    for c in asm.children:
        k = re.sub(r"\d+$", "", c.label)
        if k in ("screw", "insert"):
            ctr = c.bounding_box().center()
            k = "%s(%.1f,%.1f)" % (k, ctr.X, ctr.Y)
        assert k not in parts, "two parts named " + k
        parts[k] = c
    assert len(parts) == 46, "expected 46 parts, got %d: %s" % (len(parts), sorted(parts))
    lid = {k for k in parts if k in LID or k.startswith("insert(")
           or (k.startswith("screw(") and parts[k].bounding_box().min.Z > CP.PART_Z)}   # bracket screws hang from the lid
    assert len(lid) == len(LID) + 10 + 6, "lid group: %s" % sorted(lid)
    for k in lid:
        moved = Pos(0, 0, LID_DZ) * parts[k]
        moved.color = parts[k].color
        parts[k] = moved
    return parts


def apart(a, b):
    return (a.min.X > b.max.X or b.min.X > a.max.X or a.min.Y > b.max.Y or b.min.Y > a.max.Y
            or a.min.Z > b.max.Z or b.min.Z > a.max.Z)


def ivol(a, b):
    tot = 0.0
    for x in a.solids() or [a]:
        for y in b.solids() or [b]:
            if not apart(x.bounding_box(), y.bounding_box()):
                c = x & y
                if c is not None:
                    tot += c.volume
    return tot


if __name__ == "__main__":
    parts = closed_stack()
    print("lid group raised %.2f mm: the 1.0 mm gasket clamped %d %%" % (LID_DZ, SQUEEZE * 100))
    fails = 0
    n = 0
    for (na, a), (nb, b) in itertools.combinations(sorted(parts.items()), 2):
        if apart(a.bounding_box(), b.bounding_box()):
            continue
        n += 1
        v = ivol(a, b)
        if v <= ZERO:
            continue
        rule = next((r for r in EXPECTED if re.match(r[0], na) and re.match(r[1], nb)), None)
        ok = rule is not None and v <= rule[2]
        fails += not ok
        print("%s %-18s %-18s %9.3f mm^3  %s" % ("OK " if ok else "***", na, nb, v,
              rule[3] if rule else "UNEXPECTED — no rule explains this overlap"))
    print("%d parts, %d pairs with touching boxes intersected" % (len(parts), n))
    print("RESULT:", "PASS" if fails == 0 else "FAIL (%d)" % fails)
    sys.exit(1 if fails else 0)
