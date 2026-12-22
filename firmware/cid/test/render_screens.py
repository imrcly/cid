#!/usr/bin/env python3
"""
Render the CID shot screen and menu at the panel's 240x320 pixels, with the
Adafruit GFX classic 5x7 font read from the installed library, so a layout
change in src/ui/display.cpp can be looked at without hardware.

    py -3 firmware/cid/test/render_screens.py   (after one `pio run`)

The geometry below mirrors src/ui/display.cpp; keep them in step.
Output: firmware/cid/test/screens-240x320.png (each screen at 2x).
"""
import pathlib
import re
import sys

from PIL import Image, ImageDraw

HERE = pathlib.Path(__file__).resolve().parent
FONT_C = HERE.parent / ".pio/libdeps/cid_mainboard/Adafruit GFX Library/glcdfont.c"

# --- mirrors src/ui/display.cpp ----------------------------------------------
W, H = 240, 320
VAL_SIZE, LBL_SIZE, BAR_SIZE = 6, 2, 2
VAL_LEFT, VAL_COLS = 4, 5
VAL_CH_H = 8 * VAL_SIZE
VAL_RIGHT = VAL_LEFT + VAL_COLS * 6 * VAL_SIZE
DEG_R, DEG_DX, DEG_DY = 4, 8, 8
LBL_X, LBL_H = 4, 20
UNIT_X = W - 4 - 2 * 6 * LBL_SIZE
BAR_H, ROW0_Y = 26, 30
ROW1_Y = ROW0_Y + LBL_H + VAL_CH_H
ROW2_Y = ROW1_Y + LBL_H + VAL_CH_H
STRIP_Y = ROW2_Y + LBL_H + VAL_CH_H + 2
COLS_1, COLS_2 = (W - 8) // 6, (W - 8) // 12

def rgb565(c):
    return (((c >> 11) & 0x1F) * 255 // 31, ((c >> 5) & 0x3F) * 255 // 63, (c & 0x1F) * 255 // 31)

BLACK, WHITE, CYAN, GREEN = (0, 0, 0), (255, 255, 255), (0, 255, 255), (0, 255, 0)
CAUTION, RULE = rgb565(0xFD20), rgb565(0x39C7)

FONT = [int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", FONT_C.read_text())] if FONT_C.exists() else []


def wrap(text, max_cols):
    """Lines as display.cpp drawWrapped() breaks them (words, hard-clipped at max_cols)."""
    lines, line = [], ""
    for word in text.split():
        if line and len(line) + 1 + len(word) > max_cols:
            lines.append(line)
            line = ""
        line = (line + " " + word) if line else word[:max_cols]
    if line:
        lines.append(line)
    return lines


class Panel:
    def __init__(self):
        self.img = Image.new("RGB", (W, H), BLACK)
        self.d = ImageDraw.Draw(self.img)

    def text(self, x, y, s, size, fg, bg=BLACK):
        for ch in s:
            c = ord(ch)
            for i in range(6):
                line = FONT[c * 5 + i] if i < 5 else 0
                for j in range(8):
                    col = fg if (line >> j) & 1 else bg
                    self.d.rectangle([x + i * size, y + j * size,
                                      x + (i + 1) * size - 1, y + (j + 1) * size - 1], fill=col)
            x += 6 * size

    def wrapped(self, x0, y, max_cols, size, fg, text):
        for line in wrap(text, max_cols):
            if y + 8 * size <= H:
                self.text(x0, y, line, size, fg)
            y += 8 * size
        return y


def value_row(p, row_y, label, val, unit, degree, colour):
    p.text(LBL_X, row_y, label, LBL_SIZE, CYAN)
    if unit:
        p.text(UNIT_X, row_y, unit, LBL_SIZE, CYAN)
    p.text(VAL_LEFT, row_y + LBL_H, val.rjust(VAL_COLS), VAL_SIZE, colour)
    if degree:
        cx, cy = VAL_RIGHT + DEG_DX, row_y + LBL_H + DEG_DY
        p.d.ellipse([cx - DEG_R, cy - DEG_R, cx + DEG_R, cy + DEG_R], outline=CYAN)


def shot_screen(warning, colour):
    p = Panel()
    p.text(4, 5, "TopoDroid", BAR_SIZE, CYAN)
    batt = "4.1V 87%"
    p.text(W - 4 - 6 * BAR_SIZE * len(batt), 5, batt, BAR_SIZE, WHITE)
    p.d.line([0, BAR_H - 1, W - 1, BAR_H - 1], fill=RULE)
    value_row(p, ROW0_Y, "DIST", "123.4", "ft", False, colour)
    value_row(p, ROW1_Y, "AZ", "359.9", None, True, colour)
    value_row(p, ROW2_Y, "INC", "+12.3", None, True, colour)
    p.d.line([0, STRIP_Y - 2, W - 1, STRIP_Y - 2], fill=RULE)
    if warning:   # size 2 when it fits the strip, else size 1 (drawStrip)
        if STRIP_Y + 2 + 16 * len(wrap(warning, COLS_2)) <= H:
            p.wrapped(4, STRIP_Y + 2, COLS_2, 2, CAUTION, warning)
        else:
            p.wrapped(4, STRIP_Y + 2, COLS_1, 1, CAUTION, warning)
    else:
        p.text(4, STRIP_Y + 2, "REF flat back", 2, CYAN)
    return p.img


def menu_screen():
    items = ["Full calibration", "Quick compass tune-up", "Quick tilt tune-up",
             "Quick laser tune-up", "Distance reference", "Verify device",
             "LRUD station", "Power off", "Back to survey"]
    rows = [("> " if i == 1 else "  ") + it for i, it in enumerate(items)]
    p = Panel()
    y = p.wrapped(4, 4, COLS_2, 2, CYAN, "MENU  (UP/DOWN, SHOT)")
    p.d.line([0, y, W - 1, y], fill=RULE)
    y += 4
    fits = y + sum(16 * len(wrap(r, COLS_2)) for r in rows) <= H   # showChecklist: size 2 if every line fits
    sz, cols = (2, COLS_2) if fits else (1, COLS_1)
    for i, row in enumerate(rows):
        y = p.wrapped(4, y, cols, sz, GREEN if i == 1 else WHITE, row)
    return p.img


def main():
    if not FONT:
        sys.exit(f"missing {FONT_C} -- run `pio run` once to fetch the libraries")
    shots = [shot_screen(None, GREEN),
             shot_screen("Weak laser return - re-aim", CAUTION),
             shot_screen("Nearby steel or magnet - the two compasses disagree; move away from metal and re-shoot", CAUTION),
             menu_screen()]
    gap, k = 12, 2
    sheet = Image.new("RGB", (len(shots) * (W * k + gap) + gap, H * k + 2 * gap), (90, 90, 90))
    for n, im in enumerate(shots):
        sheet.paste(im.resize((W * k, H * k), Image.NEAREST), (gap + n * (W * k + gap), gap))
    out = HERE / f"screens-{W}x{H}.png"
    sheet.save(out)
    print(out)


if __name__ == "__main__":
    main()
