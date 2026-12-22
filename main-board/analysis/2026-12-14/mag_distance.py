"""Courtyard-edge and centre distance (mm) of every footprint to U1 and U2; rewrites the table in non-magnetic-audit.md.

"C:/Program Files/KiCad/10.0/bin/python.exe" mag_distance.py
"""
import math, pathlib, re
import pcbnew

MB = pathlib.Path(__file__).resolve().parents[2]
b = pcbnew.LoadBoard(str(MB / "main-board.kicad_pcb"))
mags = [b.FindFootprintByReference(r).GetPosition() for r in ("U1", "U2")]


def edge(p, box):
    return math.hypot(max(box.GetLeft() - p.x, 0, p.x - box.GetRight()), max(box.GetTop() - p.y, 0, p.y - box.GetBottom())) / 1e6


doc = MB / "non-magnetic-audit.md"
raw = doc.read_bytes().decode("utf-8")
nl = "\r\n" if "\r\n" in raw else "\n"
text = raw.replace("\r\n", "\n")
head = "| Ref | edge→U1 | edge→U2 | **edge min** | ctr min |\n|---|---|---|---|---|\n"
start = text.index(head) + len(head)
end = text.index("\n\n", start) + 1
labels = {re.search(r"[A-Z]+\d+", c).group(): c for c in (l.split("|")[1].strip() for l in text[start:end].splitlines())}
rows = []
for f in b.GetFootprints():
    r, at = f.GetReference(), f.GetPosition()
    box = f.GetCourtyard(f.GetLayer()).BBox()
    e = [edge(p, box) for p in mags]
    c = min(math.hypot(at.x - p.x, at.y - p.y) / 1e6 for p in mags)
    label = labels.pop(r, f"{r} (bare pad, rear)" if r.startswith("TP") else r)
    rows.append((min(e), c, f"| {label} | {e[0]:.1f} | {e[1]:.1f} | **{min(e):.1f}** | {c:.1f} |\n"))
assert not labels, f"rows with no footprint: {labels}"
doc.write_bytes((text[:start] + "".join(x[2] for x in sorted(rows)) + text[end:]).replace("\n", nl).encode("utf-8"))
print(len(rows), "rows")
