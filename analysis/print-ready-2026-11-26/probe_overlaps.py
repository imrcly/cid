"""Where the unexplained assembly overlaps sit, and the M3 clamshell thread engagement with the gasket in.

Reads out/cid_assembly.step only.   py -3 probe_overlaps.py
"""
import os, re
from build123d import import_step

CID = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
asm = import_step(os.path.join(CID, "case", "parametric", "out", "cid_assembly.step"))
by = {}
for c in asm.children:
    by.setdefault(re.sub(r"\d+$", "", c.label), []).append(c)


def pieces(a, b):
    out = []
    for x in a.solids():
        for y in b.solids():
            c = x & y
            if c is not None and c.volume > 1e-4:
                out.extend(c.solids() or [c])
    return out


def fmt(bb):
    return "X %.2f..%.2f Y %.2f..%.2f Z %.2f..%.2f" % (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)


usb, base, nut = by["usbc_connector"][0], by["cid_base"][0], by["m11_nut"][0]
brk, cpcb = by["cid_bracket"][0], by["contact_pcb"][0]
print("usbc_connector solids:", len(usb.solids()), " bbox", fmt(usb.bounding_box()))
for i, s in enumerate(usb.solids()):
    print("   usb solid %d vol %.2f  %s" % (i, s.volume, fmt(s.bounding_box())))
for nm, a, b in (("usbc x base", usb, base), ("nut x usbc", nut, usb), ("bracket x contact_pcb", brk, cpcb)):
    ps = pieces(a, b)
    print("%s: %d piece(s), %.3f mm^3" % (nm, len(ps), sum(p.volume for p in ps)))
    for p in sorted(ps, key=lambda p: -p.volume)[:12]:
        print("   %.3f mm^3  %s" % (p.volume, fmt(p.bounding_box())))

# M3 clamshell screws: the 10 screws whose shank runs up from the base counterbore into the lid inserts
m3 = [s for s in by["screw"] if not 0.0 < s.bounding_box().center().X < 42.0]   # SCREW_X = -2.75 / 44.75
ins = by["insert"]
print("M3 clamshell screws found:", len(m3), " inserts:", len(ins))
s0, i0 = m3[0].bounding_box(), ins[0].bounding_box()
print("M3 screw bbox", fmt(s0), "  insert bbox", fmt(i0))
PART_Z, GASKET_T = 19.0, 1.0
for state, dz in (("modelled, halves touching", 0.0), ("clamped, gasket 25% squeezed", 0.75 * GASKET_T),
                  ("first thread, gasket resting on the 0.35 rib", 0.35 + GASKET_T)):
    lo, hi = i0.min.Z + dz, i0.max.Z + dz
    eng = max(0.0, min(s0.max.Z, hi) - lo)
    print("  %-46s insert Z %.2f..%.2f, screw tip Z %.2f -> engagement %.2f mm (%.1f turns at 0.5 pitch)"
          % (state, lo, hi, s0.max.Z, eng, eng / 0.5))
