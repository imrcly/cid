"""Do two Gerber layers in two PCBWay zips draw the same objects, in any order?

  py -3 gerber_same_objects.py A.zip B.zip LAYER.gbr [LAYER.gbr ...]

Each draw or region is taken with the aperture, net and polarity in force when it is drawn, and the
two files are compared as multisets of those objects. Order is irrelevant only while every object is
dark (%LPD); a layer with clear polarity (%LPC) is reported, since order then matters.
"""
import collections
import re
import sys
import zipfile


def objects(text):
    state = {"D": None, "N": None, "LP": "D"}
    out, region, here, mode = collections.Counter(), None, (None, None), "G01"
    for line in text.splitlines():
        if line in ("G01*", "G02*", "G03*"):
            mode = line[:3]
            if region is not None:
                region.append(line)
            continue
        m = re.fullmatch(r"(?:X(-?\d+))?(?:Y(-?\d+))?(?:I(-?\d+))?(?:J(-?\d+))?D0([123])\*", line)
        if m and region is None:  # a flash, a move, or a draw from the current point
            to = (m[1] or here[0], m[2] or here[1])
            if m[5] != "2":
                what = ("flash", to) if m[5] == "3" else ("draw", mode, here, to, m[3], m[4])
                out[(what, state["D"], state["N"], state["LP"])] += 1
            here = to
            continue
        if line.startswith(("G04", "%TF.", "%TD")) or not line:
            continue
        if m := re.match(r"%TO\.N,(.*)\*%", line):
            state["N"] = m[1]
        elif m := re.match(r"%LP([DC])\*%", line):
            state["LP"] = m[1]
        elif m := re.fullmatch(r"(?:G54)?D(\d{2,})\*", line):
            if int(m[1]) >= 10:
                state["D"] = m[1]
        elif line == "G36*":
            region = []
        elif line == "G37*":
            out[(("region", tuple(region)), None, state["N"], state["LP"])] += 1
            region = None
        elif region is not None:
            region.append(line)
    return out, any(k[3] == "C" for k in out)


za, zb = (zipfile.ZipFile(p) for p in sys.argv[1:3])
for layer in sys.argv[3:]:
    a, clear_a = objects(za.read(layer).decode())
    b, clear_b = objects(zb.read(layer).decode())
    verdict = "same objects" if a == b else f"DIFFERENT: {sum((a - b).values())} only in A, {sum((b - a).values())} only in B"
    print(f"{layer:24s} {sum(a.values())} vs {sum(b.values())} objects, {verdict}"
          + ("; has clear polarity, order matters" if clear_a or clear_b else ""))
