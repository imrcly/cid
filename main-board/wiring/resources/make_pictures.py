"""Pin-1 pictures for the CID harness diagrams, cropped from the JST datasheets (rendered at 200 dpi into _pages/),
the contact PCB's underside render (kicad-cli pcb render --side bottom) and the rear-contact render.
    pdftoppm -r 200 -f 2 -l 2 -png reference/jst-sh-series-eSH.pdf _pages/sh200
    pdftoppm -r 200 -f 3 -l 3 -png reference/JST_PH_datasheet.pdf _pages/ph200
    py -3 make_pictures.py
"""
import os

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "_pages")
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))

CROPS = [   # (source, box at the source's own resolution, output)
    (os.path.join(P, "sh200-2.png"), (150, 1255, 800, 1600), "SHR-housing-pin1.png"),     # "Without protrusions" view
    (os.path.join(P, "ph200-3.png"), (190, 470, 780, 790), "PHR-housing-pin1.png"),       # PHR housing view
    (os.path.join(P, "cpcb-bottom.png"), (220, 1180, 640, 1330), "contact-pcb-J4-lands.png"),
    (os.path.join(ROOT, "case", "checks", "pad-charger", "inside.png"), None, "rear-contact-lugs.png"),
]
for src, box, out in CROPS:
    im = Image.open(src)
    (im.crop(box) if box else im).save(os.path.join(HERE, out))
    print(out, (im.crop(box) if box else im).size)
