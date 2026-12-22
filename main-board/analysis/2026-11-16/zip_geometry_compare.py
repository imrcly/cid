"""Compare the geometry of two fab zips independent of file order and aperture numbering: each Gerber becomes
a multiset of (aperture definition, operation, x, y) and each Excellon a multiset of (tool diameter, x, y).
Files are paired by layer (KiCad's _Silkscreen vs PCBWay's _SilkS naming are matched).

usage: py -3 zip_geometry_compare.py A.zip B.zip
"""
import re
import sys
import zipfile
from collections import Counter

ALIAS = {"F_Silkscreen": "F_SilkS", "B_Silkscreen": "B_SilkS"}


def key(name):
    stem = name.rsplit(".", 1)[0].removeprefix("main-board-")
    return ALIAS.get(stem, stem) + "." + name.rsplit(".", 1)[1]


def gerber(text):
    apertures, ops, ap, x, y = {}, Counter(), None, 0, 0
    macros = {}
    for m in re.finditer(r"%AM(\w+)\*(.*?)%", text, re.S):
        macros[m.group(1)] = m.group(2)
    for m in re.finditer(r"%ADD(\d+)([^*]*)\*%", text):
        apertures[m.group(1)] = m.group(2)
    for line in text.splitlines():
        if line.startswith("%") or line.startswith("G04"):
            continue
        sel = re.fullmatch(r"(?:G54)?D(\d+)\*", line)
        if sel and int(sel.group(1)) >= 10:
            ap = apertures[sel.group(1)]
            continue
        m = re.fullmatch(r"(?:X(-?\d+))?(?:Y(-?\d+))?(?:I-?\d+)?(?:J-?\d+)?D0([123])\*", line)
        if m:
            x = int(m.group(1)) if m.group(1) else x
            y = int(m.group(2)) if m.group(2) else y
            ops[(ap, m.group(3), x, y)] += 1
        elif line in ("G36*", "G37*"):
            ops[(line,)] += 1
    return ops


def excellon(text):
    s = 25.4 if re.search(r"^INCH", text, re.M) else 1.0  # PCBWay's plugin writes inches, KiCad's export mm
    tools, hits, tool = {}, Counter(), None
    for t, c in re.findall(r"^(T\d+)C([\d.]+)", text, re.M):
        tools[t] = round(float(c) * s, 2)
    for line in text.splitlines():
        if re.fullmatch(r"T\d+", line.strip()):
            tool = line.strip()
            continue
        m = re.fullmatch(r"X(-?[\d.]+)Y(-?[\d.]+)", line.strip())
        if m and tool:
            hits[(tools[tool], round(float(m.group(1)) * s, 2), round(float(m.group(2)) * s, 2))] += 1
    return hits


with zipfile.ZipFile(sys.argv[1]) as a, zipfile.ZipFile(sys.argv[2]) as b:
    fa = {key(n): n for n in a.namelist() if n.endswith((".gbr", ".drl"))}
    fb = {key(n): n for n in b.namelist() if n.endswith((".gbr", ".drl"))}
    for k in sorted(set(fa) & set(fb)):
        ta, tb = a.read(fa[k]).decode("ascii", "replace"), b.read(fb[k]).decode("ascii", "replace")
        ga, gb = (excellon(ta), excellon(tb)) if k.endswith(".drl") else (gerber(ta), gerber(tb))
        only_a, only_b = ga - gb, gb - ga
        if k.endswith(".drl"):  # inch files hold 0.0001 in: pair leftovers within 0.01 mm
            for h in list(only_a.elements()):
                near = next((g for g in only_b if g[0] == h[0] and abs(g[1] - h[1]) <= 0.011 and abs(g[2] - h[2]) <= 0.011), None)
                if near:
                    only_a[h] -= 1
                    only_b[near] -= 1
            only_a, only_b = +only_a, +only_b
        verdict = "same geometry" if not only_a and not only_b else f"DIFFER: {sum(only_a.values())} only in A, {sum(only_b.values())} only in B"
        print(f"{k:22} {sum(ga.values()):6} features  {verdict}")
        for item in list(only_a)[:3]:
            print("    A:", item)
        for item in list(only_b)[:3]:
            print("    B:", item)
    for k in sorted(set(fa) ^ set(fb)):
        print(f"{k:22} only in {'A' if k in fa else 'B'}")
