"""Crop a KiCad 1:1 plot (rasterised at DPI) to a board region and mark points.

usage: py -3 mark_region.py plot.png DPI x0 y0 x1 y1 out.png "label@x,y" ...
Board mm map straight to page mm (KiCad plots at absolute sheet coordinates, scale 1).
"""
import sys

from PIL import Image, ImageDraw, ImageFont

src, dpi = sys.argv[1], float(sys.argv[2])
x0, y0, x1, y1 = (float(v) for v in sys.argv[3:7])
out = sys.argv[7]
px = dpi / 25.4
im = Image.open(src).convert("RGB")
d = ImageDraw.Draw(im)
font = ImageFont.load_default(size=int(1.2 * px))
for spec in sys.argv[8:]:
    label, xy = spec.split("@")
    x, y = (float(v) * px for v in xy.split(","))
    r = 0.9 * px
    d.ellipse((x - r, y - r, x + r, y + r), outline=(220, 0, 0), width=max(2, int(0.15 * px)))
    d.text((x + r + 2, y - r), label, fill=(220, 0, 0), font=font)
im.crop((int(x0 * px), int(y0 * px), int(x1 * px), int(y1 * px))).save(out)
