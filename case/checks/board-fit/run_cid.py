"""CID board-fit driver. Run:  py -3 run_cid.py        (from any directory; export the live board first, see SKILL.md)

Known answer: the case against case/hardware/main-board3.step (the board it was designed for) must have no FAIL row.
The assert at the end is that self-check; reports are written before it runs.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CID = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "parametric")))
sys.path.insert(0, r"C:\Users\tmiller\Documents\Projects\claude-house-skills\board-fit\scripts")
from build123d import Pos, Rotation, Cylinder, Align, import_step, export_step, Compound
import cid_params as CP
import boardfit as bf
import drift

OUT = os.path.join(CID, "case", "parametric", "out")
HW = os.path.join(CID, "case", "hardware")
PCB = os.path.join(CID, "main-board", "main-board.kicad_pcb")
PLACE = (-96, 215, 13.2)   # = verify_fits' board transform; global frame the case is built in (case/README.md)

design = bf.Board(os.path.join(HW, "main-board3.step"), PCB, PLACE)
live = bf.Board(os.path.join(HERE, "live-board.step"), PCB, PLACE)

case = {n: import_step(os.path.join(OUT, n + ".step")) for n in ("cid_base", "cid_top", "cid_bracket", "cid_laser_clip")}

# case-defined neighbours, placed exactly as verify_fits places them
bat = Pos(18.5, 82.5, -17.78) * (Rotation(0, 0, 90) * import_step(os.path.join(HW, "GM-NM103450-PCB-filler.stp")))
_scr = (Cylinder(CP.M25_PILOT_D / 2, CP.M25_L, rotation=(-90, 0, 0), align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Cylinder(CP.M25_HEAD_D / 2, 1.75, rotation=(90, 0, 0), align=(Align.CENTER, Align.CENTER, Align.MIN)))
contacts = Compound([Pos(x, CP.OY1 - CP.M25_L, z) * _scr for x, z in CP.CHG_PTS]
                    + [CP.chg_lug(x, z) for x, z in CP.CHG_PTS])   # rear contact screws + solder lugs
keep = {"battery": bat, "laser module": CP.laser_module(), "LCD module": CP.lcd_module(), "rear contact screws + lugs": contacts}


def check(b):
    rows = bf.outline_clearance(b, case)
    rows += bf.mounting_holes(b, case["cid_base"], screw_d=2.5, pilot_d=CP.M25_PILOT_D)   # M2.5 screw, 2.2 printed pilot
    rows += bf.components(b, case, lid="cid_top")
    rows += bf.keepouts(b, keep)
    # (d) no connector aperture: the rear contacts are screws threaded through the wall (verify_fits checks them)
    return rows


results = {}
for tag, b in (("design", design), ("live", live)):
    rows = check(b)
    results[tag] = bf.write(rows, os.path.join(HERE, "report-" + tag), "CID board fit, %s board" % tag)
    print(tag, "FAIL rows:", len(results[tag]))
    for r in results[tag]:
        print("  ", r["check"], "|", r["item"], "|", r["ref"], "|", r["measured"], "|", r["limit"], "|", r["margin"], "|", r["note"])

diffs, counts = drift.compare(design, live)
with open(os.path.join(HERE, "drift.md"), "w", encoding="utf-8") as f:
    f.write("# Drift: main-board3.step vs live export\n\n%s. %d differences.\n\n| item | ref | design | live | delta | note |\n|---|---|---|---|---|---|\n" % (counts, len(diffs)))
    for d in diffs:
        f.write("| %(item)s | %(ref)s | %(design)s | %(live)s | %(delta)s | %(note)s |\n" % d)
print("drift:", counts, len(diffs), "differences")

# known-answer test of the drift detector: one component nudged 0.5 mm must be the only new difference
_c = next(c for c in live.comps if c is not live.body)
_orig = _c["shape"]
_c["shape"] = Pos(0.5, 0, 0) * _orig
_d = [d for d in drift.compare(design, live)[0] if d not in diffs]
_c["shape"] = _orig
assert len(_d) == 1 and _d[0]["ref"] == _c["ref"], _d

# scene files for render_view / cross_sections in the build123d-mcp session
sc = os.path.join(HERE, "scene")
os.makedirs(sc, exist_ok=True)
for n, s in case.items():
    export_step(Compound(s.solids()), os.path.join(sc, n + ".step"))   # import_step wraps a compound as a Solid, which export_step refuses
export_step(Compound([c["shape"] for c in live.comps]), os.path.join(sc, "board-live.step"))
export_step(Compound([c["shape"] for c in design.comps]), os.path.join(sc, "board-design.step"))
export_step(contacts, os.path.join(sc, "contact-screws.step"))

assert not results["design"], "KNOWN ANSWER FAILED: the case does not pass against main-board3.step: %d FAIL rows (report-design.md)" % len(results["design"])
print("self-check OK: case passes against main-board3.step")
