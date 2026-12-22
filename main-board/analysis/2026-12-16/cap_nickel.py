"""Estimate the nickel in each ceramic near U1 and U2, its share of the magnetic effect, and the field it could leave.

Run with KiCad's Python: cap_nickel.py <main-board.kicad_pcb>
No maker publishes the nickel mass. This is geometry: overlap area = C d / (eps0 er), one electrode per
dielectric layer. Layer thicknesses and er below are assumptions, good to about a factor of two.
"""
import re
import sys

import pcbnew

EPS0, NI_DENSITY, NI_MS = 8.85e-12, 8900, 4.85e5


def microfarads(value):
    m = re.match(r"([\d.]+)\s*([unpµ])", value)
    return float(m[1]) * {"u": 1, "µ": 1, "n": 1e-3, "p": 1e-6}[m[2]] if m else 0


def nickel_mg(uf):
    d, er, t = (2e-6, 2500, 0.8e-6) if uf < 0.3 else (0.6e-6, 3000, 0.4e-6)
    return uf * 1e-6 * d / (EPS0 * er) * t * NI_DENSITY * 1e6


def leftover_ut(mg, mm, share_of_saturation):
    """Dipole field on the axis, in µT."""
    return 1e-7 * 2 * mg * 1e-6 / NI_DENSITY * NI_MS * share_of_saturation / (mm * 1e-3) ** 3 * 1e6


assert 6.9 > nickel_mg(22) > nickel_mg(10), "nickel must stay below the part's 6.9 mg total weight"

board = pcbnew.LoadBoard(sys.argv[1])
for ref in ("U1", "U2"):
    c = board.FindFootprintByReference(ref).GetPosition()
    rows = []
    for f in board.GetFootprints():
        if not re.match(r"C\d", f.GetReference()):
            continue
        p = f.GetPosition()
        mm = pcbnew.ToMM(int(((p.x - c.x) ** 2 + (p.y - c.y) ** 2) ** 0.5))
        mg = nickel_mg(microfarads(f.GetValue()))
        rows.append((mg / mm**3, f.GetReference(), f.GetValue(), mm, mg))
    total = sum(r[0] for r in rows)
    print(f"{ref}: part, value, centre distance mm, nickel mg, share of nickel / distance^3, "
          "field left at 0.1 % and 1 % of saturation, uT")
    for w, r, v, mm, mg in sorted(rows, reverse=True)[:6]:
        print(f"  {r:4} {v:6} {mm:5.2f} {mg:6.3f} {w / total:5.0%} "
              f"{leftover_ut(mg, mm, 0.001):7.3f} {leftover_ut(mg, mm, 0.01):7.2f}")
