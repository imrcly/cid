"""Can the M11 pigtail's end be pushed through the rear wall's keyed M11 hole (BUILD.md 5 feeds the
port in from outside, pigtail first)? The hole is read from out/cid_base.step by bd_harness.passage.

- SHR-06V-S (JST SH, the housing J1 takes): catalog.housing("SHR-06V-S", 6), 7.0 x 2.8 x 5.0.
- The pigtail's factory 2.0 mm-pitch 6-way housing: its size is not on the port's sheet
  (reference/6153+datasheet.png). Shown here as a JST PHR-6 (catalog: 13.8 x 4.5 x 6.85) only to
  show where a housing that size lands; caliper the real one.
Each row says, on a FAIL, whether the housing can come off its contacts (catalog contacts_removable).
Run from the repo root: py -3 analysis/m11-hole-passage-2026-11-25/m11_hole_passage.py
"""
import os
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.path.normpath(os.path.join(os.getcwd(), "..", "bd_harness")))
import cid_params as CP  # noqa: E402
from build123d import import_step  # noqa: E402
from bd_harness import catalog, passage, report  # noqa: E402

OUT = "analysis/m11-hole-passage-2026-11-25"
base = import_step(os.path.join(CP.OUT, "cid_base.step"))
at = (CP.M11_CX, (CP.M11_PANEL_Y + CP.M11_FLANGE_Y) / 2, CP.M11_CZ)   # mid-wall on the barrel axis
print(f"hole axis through {tuple(round(c, 2) for c in at)} along Y; wall Y {CP.M11_PANEL_Y:.2f}..{CP.M11_FLANGE_Y:.2f}")
for mpn, name, png in [("SHR-06V-S", "SHR-06V-S", "shr-06v-s.png"),
                       ("PHR-6", "PHR-6 (factory housing stand-in, hypothetical)", "ph-size-6-way.png")]:
    p = passage(catalog.housing(mpn, 6), base, at, (0, 1, 0), clearance=0.1, name=name,
                removable=catalog.connector(mpn).contacts_removable)
    report([p.row])
    p.plot(os.path.join(OUT, png))
