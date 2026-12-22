"""
CID cut file — the clear laser PANE, as a 1:1 SVG cut file for a CO2 laser. (The parting gasket is cast:
cid_gasket_mould.py.)

The LCD glass itself is sealed to the lid with silicone adhesive; the panes sheet also carries a SCREEN
STAND-IN BLANK cut to the glass outline, to bond into the pocket for a water test before a display is
fitted.

The LASER window is BONDED: case wall aperture -> clear PANE bonded to the wall land (the bond is the
seal — no gasket). The laser module is held by spring features printed into the base.

SVG in mm, 1:1, hairline red (#FF0000) = through-cut — K40 Whisperer's vector-cut colour (black there
means raster engrave). Imports straight into LightBurn / most CO2 software at real size.

Run:  python case/parametric/gen_window_cutfiles.py
Out (case/parametric/out/): cid_panes_cut.svg
"""
from cid_params import *

LAS_PANE_T = 1.5

# --- tiny SVG helpers -------------------------------------------------------
def rrect(x, y, w, h, r):
    return (f'  <rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
            f'rx="{r:.2f}" ry="{r:.2f}" fill="none" stroke="#FF0000" stroke-width="0.1"/>\n')

def svg(body, w, h):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.1f}mm" height="{h:.1f}mm" '
            f'viewBox="0 0 {w:.1f} {h:.1f}">\n{body}</svg>\n')


# --- LASER PANE (clear cast acrylic, AR-coated, 1.5 thick) ----------------------------------------
p = "  <!-- laser pane 31 x 15.6 x 1.5 (AR, bonded from inside) -->\n"
p += rrect(5.0, 5.0, LAS_PANE_W, LAS_PANE_H, 2.0)
# screen stand-in blank = the LCD glass outline off the STEP (the lid pocket is this + SCR_POCKET_CLR per side)
gb = lcd_glass_bb()
BLANK_W, BLANK_L = gb.size.X, gb.size.Y
bx = 5.0 + LAS_PANE_W + 5.0
p += "  <!-- screen stand-in blank %.2f x %.2f (water test without a display) -->\n" % (BLANK_W, BLANK_L)
p += rrect(bx, 5.0, BLANK_W, BLANK_L, 0.0)
open(os.path.join(OUT, "cid_panes_cut.svg"), "w", newline="\n").write(svg(p, bx + BLANK_W + 5.0, 5.0 + max(LAS_PANE_H, BLANK_L) + 5.0))

# --- report -----------------------------------------------------------------
print("PANES (clear cast acrylic): laser %g x %g x %g (AR-coat) + screen stand-in blank %.2f x %.2f"
      % (LAS_PANE_W, LAS_PANE_H, LAS_PANE_T, BLANK_W, BLANK_L))
print("wrote cid_panes_cut.svg to", OUT)
