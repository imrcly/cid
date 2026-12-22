"""Put the two GerbView screenshots of the v3 gerbers (F.Cu and B.Cu around R30) side by
side with labels. Run from this folder: py -3 annotate_r30.py -> gerbview-v3-r30.png.
Pixel marks are from the screenshots at GerbView zoom 11.46 (40.8 px/mm), cursor on R30
(108.5, 110.5)."""
from PIL import Image, ImageDraw

VIEW = (35, 102, 933, 662)  # GerbView canvas inside the 1280x720 window
shots = [("gerbview-v3-r30-fcu.png", "F.Cu (top copper)",
          [((480, 383), -30, "R30 27R"), ((513, 362), 14, "SCK via")]),
         ("gerbview-v3-r30-bcu.png", "B.Cu (bottom copper)",
          [((513, 362), 14, "SCK via"), ((513, 334), 12, "GND via"), ((760, 362), 0, "SCK run to J5 ->")])]

w, h = VIEW[2] - VIEW[0], VIEW[3] - VIEW[1]
sheet = Image.new("RGB", (2 * w + 30, h + 50), (40, 40, 40))
d = ImageDraw.Draw(sheet)
for i, (name, title, marks) in enumerate(shots):
    x0 = 10 + i * (w + 10)
    sheet.paste(Image.open(name).crop(VIEW), (x0, 40))
    d.text((x0, 12), title + "  -  main-board-v3.kicad_pcb.zip gerbers in KiCad GerbView", fill=(255, 255, 255))
    for (px, py), r, label in marks:  # r < 0: label on the left of the ring
        cx, cy, a = x0 + px - VIEW[0], 40 + py - VIEW[1], abs(r)
        if a:
            d.ellipse([cx - a, cy - a, cx + a, cy + a], outline=(255, 255, 0), width=3)
        tx = cx - a - 8 - d.textlength(label) if r < 0 else cx + a + 6
        d.text((tx, cy - 6 if r < 0 else cy - 22), label, fill=(255, 255, 0))
sheet.save("gerbview-v3-r30.png")
print("gerbview-v3-r30.png")
