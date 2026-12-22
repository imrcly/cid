"""Section the keypad mould cavity print copy at the two preprint_check thin-flag heights."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from build123d import *

STEP = sys.argv[1]
OUT = sys.argv[2]
FLAGS = [(10.15, 16.0, -6.1), (11.12, 24.5, -25.7)]

shape = import_step(STEP)
bb = shape.bounding_box()
fig, axes = plt.subplots(2, 2, figsize=(14, 13))
for row, (z, fx, fy) in enumerate(FLAGS):
    sec = shape & (Pos(0, 0, z) * Box(bb.size.X * 3, bb.size.Y * 3, 0.02))
    for col, half in enumerate((None, 6.0)):
        ax = axes[row][col]
        for f in sec.faces():
            if abs(f.normal_at(f.center()).Z) < 0.999 or f.center().Z < z:
                continue
            for w in [f.outer_wire()] + list(f.inner_wires()):
                pts = [w.position_at(t / 400) for t in range(401)]
                ax.fill([p.X for p in pts], [p.Y for p in pts],
                        color="0.75" if w is f.outer_wire() else "white", zorder=1 if w is f.outer_wire() else 2)
                ax.plot([p.X for p in pts], [p.Y for p in pts], "k-", lw=0.6, zorder=3)
        ax.plot(fx, fy, "r+", ms=22, mew=2, zorder=4)
        ax.set_aspect("equal")
        if half:
            ax.set_xlim(fx - half, fx + half)
            ax.set_ylim(fy - half, fy + half)
            ax.grid(True, lw=0.3)
        ax.set_title("z=%.2f %s  flag at (%.1f, %.1f)" % (z, "zoom" if half else "full", fx, fy))
fig.suptitle("mould cavity print copy: grey = material, red + = preprint_check thin flag")
fig.savefig(OUT, dpi=110, bbox_inches="tight")
print("wrote", OUT)
