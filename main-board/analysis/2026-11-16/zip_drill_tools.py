"""Tool table and hit count of every Excellon drill file in a fab zip, in mm.

usage: py -3 zip_drill_tools.py FAB.zip
"""
import re
import sys
import zipfile
from collections import Counter

with zipfile.ZipFile(sys.argv[1]) as z:
    for name in z.namelist():
        if not name.lower().endswith((".drl", ".xln", ".exc")):
            continue
        text = z.read(name).decode("ascii", errors="replace")
        scale = 25.4 if re.search(r"^INCH", text, re.M) else 1.0
        tools = {t: float(c) * scale for t, c in re.findall(r"^(T\d+)C([\d.]+)", text, re.M)}
        hits, tool = Counter(), None
        for line in text.splitlines():
            m = re.fullmatch(r"(T\d+)", line.strip())
            if m:
                tool = m.group(1)
            elif tool and (line.startswith("X") or line.startswith("Y") or line.startswith("G85")):
                hits[tool] += 1
        print(name)
        for t, d in sorted(tools.items(), key=lambda kv: kv[1]):
            print(f"  {t}: {d:.3f} mm  x {hits[t]}")
