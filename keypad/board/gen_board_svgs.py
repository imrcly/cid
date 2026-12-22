#!/usr/bin/env python3
"""Generate dimensioned contact-PCB drawing, electrical schematic, and IP67 seal
section for the CID silicone keypad. Numbers mirror keypad/design-spec.md.
Run: python gen_board_svgs.py"""
import math, os, sys
OUT = os.path.dirname(os.path.abspath(__file__))

# keypad_params.py (SINGLE SOURCE OF TRUTH for button geometry) is one dir up.
sys.path.insert(0, os.path.dirname(OUT))
import keypad_params as kp

PAD_W, PAD_L = kp.PCB_W, kp.PCB_L
CASE_W = 61.0                       # case outer width (REV S: 58 -> 61, tmiller-approved)
# label, x, y, pill_d, field_d, btn_net.  Centres == silicone button centres BY CONSTRUCTION
# (keypad_params.BUTTONS); pill O = 2*contact_r; field O = FIELD_D_SHOT/NAV.
SHIFT_X, SHIFT_Y = kp.OFFSET_X - kp.PCB_X0, kp.OFFSET_Y - kp.PCB_Y0   # keypad-local -> PCB DATUM(0,0)
KEYS = [(name, lx + SHIFT_X, ly + SHIFT_Y, 2*kp.contact_r(is_shot),
         kp.FIELD_D_SHOT if is_shot else kp.FIELD_D_NAV, f"BTN_{name}")
        for (name, lx, ly, is_shot) in kp.BUTTONS]
MTG = [(2.6, 2.6), (PAD_W-2.6, 2.6), (2.6, PAD_L-2.6), (PAD_W-2.6, PAD_L-2.6)]  # M2 mounting holes
FINGER, GAP = kp.FINGER, kp.GAP

def hdr(w, h):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" '
            f'font-family="Helvetica,Arial,sans-serif"><rect width="{w}" height="{h}" fill="#fff"/>')

def interdigit(cx, cy, fd, S, ox, oy):
    r = fd/2.0; pitch = FINGER+GAP; n = int(fd//pitch); n -= (n+1) % 2
    x0 = cx-(n-1)*pitch/2.0
    out = [f'<circle cx="{cx*S+ox:.1f}" cy="{oy-cy*S:.1f}" r="{r*S:.1f}" fill="none" stroke="#b08400" stroke-width="0.7" stroke-dasharray="2 2"/>']
    for i in range(n):
        fx = x0+i*pitch; half = math.sqrt(max(0.0, r*r-(fx-cx)**2)); X = fx*S+ox
        col = "#caa000" if i % 2 == 0 else "#444"
        out.append(f'<line x1="{X:.1f}" y1="{oy-(cy-half)*S:.1f}" x2="{X:.1f}" y2="{oy-(cy+half)*S:.1f}" stroke="{col}" stroke-width="{FINGER*S:.1f}"/>')
    out.append(f'<line x1="{(cx-r)*S+ox:.1f}" y1="{oy-(cy+r+0.6)*S:.1f}" x2="{(cx+r)*S+ox:.1f}" y2="{oy-(cy+r+0.6)*S:.1f}" stroke="#caa000" stroke-width="1.6"/>')
    out.append(f'<line x1="{(cx-r)*S+ox:.1f}" y1="{oy-(cy-r-0.6)*S:.1f}" x2="{(cx+r)*S+ox:.1f}" y2="{oy-(cy-r-0.6)*S:.1f}" stroke="#444" stroke-width="1.6"/>')
    return "".join(out)

def dimh(x1, x2, ypx, txt, S, ox):
    X1, X2 = x1*S+ox, x2*S+ox
    return (f'<line x1="{X1:.1f}" y1="{ypx}" x2="{X2:.1f}" y2="{ypx}" stroke="#06c" stroke-width="0.7"/>'
            f'<line x1="{X1:.1f}" y1="{ypx-4}" x2="{X1:.1f}" y2="{ypx+4}" stroke="#06c" stroke-width="0.7"/>'
            f'<line x1="{X2:.1f}" y1="{ypx-4}" x2="{X2:.1f}" y2="{ypx+4}" stroke="#06c" stroke-width="0.7"/>'
            f'<text x="{(X1+X2)/2:.1f}" y="{ypx-3}" font-size="11" fill="#06c" text-anchor="middle">{txt}</text>')

def dimv(y1, y2, xpx, txt, S, ox, oy):
    Y1, Y2 = oy-y1*S, oy-y2*S
    return (f'<line x1="{xpx}" y1="{Y1:.1f}" x2="{xpx}" y2="{Y2:.1f}" stroke="#06c" stroke-width="0.7"/>'
            f'<line x1="{xpx-4}" y1="{Y1:.1f}" x2="{xpx+4}" y2="{Y1:.1f}" stroke="#06c" stroke-width="0.7"/>'
            f'<line x1="{xpx-4}" y1="{Y2:.1f}" x2="{xpx+4}" y2="{Y2:.1f}" stroke="#06c" stroke-width="0.7"/>'
            f'<text x="{xpx-6}" y="{(Y1+Y2)/2:.1f}" font-size="11" fill="#06c" text-anchor="end" '
            f'transform="rotate(-90 {xpx-6} {(Y1+Y2)/2:.1f})">{txt}</text>')

def contact_pcb():
    S = 9.0; ox, oy = 150.0, 110.0+PAD_L*S; W, H = 760, 760
    C = {lab: (x, y) for (lab, x, y, pill, fd, net) in KEYS}   # PCB-local (shifted) button centres
    s = [hdr(W, H)]
    s.append(f'<text x="{W/2}" y="26" font-size="17" text-anchor="middle" font-weight="bold">CID Keypad Contact PCB — top copper, ENIG (Au/Ni), 1.6 mm FR-4</text>')
    cx0 = PAD_W/2.0-CASE_W/2.0
    s.append(f'<rect x="{cx0*S+ox:.1f}" y="{oy-PAD_L*S-8:.1f}" width="{CASE_W*S:.1f}" height="{PAD_L*S+16:.1f}" fill="none" stroke="#c44" stroke-width="1" stroke-dasharray="6 4"/>')
    s.append(f'<text x="{cx0*S+ox+4:.1f}" y="{oy-PAD_L*S-12:.1f}" font-size="11" fill="#c44">case outer edge ({CASE_W:.0f} wide) - PCB centred in the case</text>')
    # PCB outline + datum
    s.append(f'<rect x="{ox:.1f}" y="{oy-PAD_L*S:.1f}" width="{PAD_W*S:.1f}" height="{PAD_L*S:.1f}" rx="{3*S:.1f}" fill="#0a5d2c" fill-opacity="0.12" stroke="#0a5d2c" stroke-width="1.5"/>')
    s.append(f'<circle cx="{ox:.1f}" cy="{oy:.1f}" r="4" fill="none" stroke="#000"/><line x1="{ox-6:.1f}" y1="{oy:.1f}" x2="{ox+6:.1f}" y2="{oy:.1f}" stroke="#000"/><line x1="{ox:.1f}" y1="{oy-6:.1f}" x2="{ox:.1f}" y2="{oy+6:.1f}" stroke="#000"/>')
    s.append(f'<text x="{ox-10:.1f}" y="{oy+16:.1f}" font-size="10" fill="#000">DATUM 0,0</text>')
    for lab, x, y, pill, fd, net in KEYS:
        s.append(interdigit(x, y, fd, S, ox, oy))
        s.append(f'<circle cx="{x*S+ox:.1f}" cy="{oy-y*S:.1f}" r="{pill/2*S:.1f}" fill="none" stroke="#888" stroke-width="0.6" stroke-dasharray="1 1"/>')
        s.append(f'<text x="{x*S+ox:.1f}" y="{oy-y*S+3:.1f}" font-size="9" fill="#111" text-anchor="middle">{lab}</text>')
        s.append(f'<text x="{x*S+ox:.1f}" y="{oy-y*S-fd/2*S-9:.1f}" font-size="8" fill="#b08400" text-anchor="middle">{net}</text>')
        s.append(f'<text x="{x*S+ox:.1f}" y="{oy-y*S+fd/2*S+12:.1f}" font-size="8" fill="#06c" text-anchor="middle">({x:.1f}, {y:.1f})</text>')
    # mounting holes
    for (hx, hy) in MTG:
        s.append(f'<circle cx="{hx*S+ox:.1f}" cy="{oy-hy*S:.1f}" r="{1.1*S:.1f}" fill="#fff" stroke="#333"/>')
        s.append(f'<line x1="{hx*S+ox-5:.1f}" y1="{oy-hy*S:.1f}" x2="{hx*S+ox+5:.1f}" y2="{oy-hy*S:.1f}" stroke="#333" stroke-width="0.5"/>')
        s.append(f'<line x1="{hx*S+ox:.1f}" y1="{oy-hy*S-5:.1f}" x2="{hx*S+ox:.1f}" y2="{oy-hy*S+5:.1f}" stroke="#333" stroke-width="0.5"/>')
    s.append(f'<text x="{MTG[0][0]*S+ox-4:.1f}" y="{oy-MTG[0][1]*S+22:.1f}" font-size="8" fill="#333">4× Ø2.2 (M2), 2.6 from edges</text>')
    # J4 solder pads on back (flying leads -> main-board connector)
    jw = 6*2.0
    s.append(f'<rect x="{(PAD_W/2-jw/2)*S+ox:.1f}" y="{oy-3.7*S:.1f}" width="{jw*S:.1f}" height="{3.0*S:.1f}" fill="none" stroke="#555" stroke-width="0.8" stroke-dasharray="3 2"/>')
    s.append(f'<text x="{PAD_W/2*S+ox:.1f}" y="{oy-1.1*S:.1f}" font-size="8" fill="#555" text-anchor="middle">J4: 6 solder pads (back), 2.0 pitch — flying leads to main-board connector</text>')
    # overall + key dims
    s.append(dimh(0, PAD_W, oy+16, f"{PAD_W:.1f}", S, ox))
    s.append(dimv(0, PAD_L, ox-26, f"{PAD_L:.1f}", S, ox, oy))
    s.append(dimh(C["UP"][0], C["MENU"][0], oy-15.5*S, f"{C['MENU'][0]-C['UP'][0]:.1f} (col pitch)", S, ox))
    s.append(dimv(C["UP"][1], C["DOWN"][1], ox-12, f"{C['DOWN'][1]-C['UP'][1]:.1f} (left-col pitch)", S, ox, oy))
    # field/pill callouts
    nx, ny = C["MENU"]; scx, scy = C["SHOT"]
    s.append(f'<text x="{ox+PAD_W*S+34:.1f}" y="{oy-ny*S:.1f}" font-size="11" fill="#b08400">nav: field Ø5.5 / pill Ø4.0</text>')
    s.append(f'<line x1="{(nx+2.75)*S+ox:.1f}" y1="{oy-ny*S:.1f}" x2="{ox+PAD_W*S+32:.1f}" y2="{oy-ny*S:.1f}" stroke="#b08400" stroke-width="0.4"/>')
    s.append(f'<text x="{ox+PAD_W*S+34:.1f}" y="{oy-scy*S:.1f}" font-size="11" fill="#b08400">SHOT: field Ø6.5 / pill Ø5.0</text>')
    s.append(f'<line x1="{(scx+3.25)*S+ox:.1f}" y1="{oy-scy*S:.1f}" x2="{ox+PAD_W*S+32:.1f}" y2="{oy-scy*S:.1f}" stroke="#b08400" stroke-width="0.4"/>')
    # tolerance block + notes
    bx, byy = 40, H-150
    s.append(f'<rect x="{bx}" y="{byy}" width="{W-80}" height="130" fill="#fafafa" stroke="#aaa"/>')
    s.append(f'<text x="{bx+10}" y="{byy+20}" font-size="12" font-weight="bold">NOTES &amp; TOLERANCES</text>')
    notes = ["Interdigitated fingers 0.40 / gap 0.40 mm; ENIG 0.05–0.10 µm Au over 3–6 µm Ni.",
             "Gold comb = BTN_x, dark comb = GND; carbon pill (≥2 mm smaller than key top) bridges them.",
             "Active-low: nRF52 internal pull-up + 330 Ω series (R15–R19) per pin; PORT/DETECT wake.",
             "Pad centers (X,Y) are from DATUM 0,0 and equal the silicone button centers — see callouts.",
             "Board 28.0 × 47.0 × 1.6 mm; general tol ±0.15 mm; hole position ±0.05 mm; finger/gap ±0.05 mm.",
             "Internal-retainer design: silicone overlay + PCB are clamped from INSIDE the case (external cover-plate / M3 edge-screw bezel deleted)."]
    for i, n in enumerate(notes):
        s.append(f'<text x="{bx+10}" y="{byy+40+i*15}" font-size="10.5" fill="#222">• {n}</text>')
    s.append('</svg>')
    open(os.path.join(OUT, "contact-pcb.svg"), "w", encoding="utf-8").write("".join(s))

def schematic():
    W, H = 760, 540; s = [hdr(W, H)]
    s.append(f'<text x="{W/2}" y="26" font-size="18" text-anchor="middle" font-weight="bold">CID Keypad — electrical schematic</text>')
    jx, jy = 590, 110
    s.append(f'<rect x="{jx}" y="{jy}" width="120" height="250" fill="none" stroke="#333" stroke-width="1.5"/>')
    s.append(f'<text x="{jx+60}" y="{jy-8}" font-size="13" text-anchor="middle" font-weight="bold">J4: 6 solder pads</text>')
    rows = [("SHOT","BTN_SHOT"),("UP","BTN_UP"),("DOWN","BTN_DOWN"),("ESC","BTN_ESC"),("MENU","BTN_MENU")]
    y0, dy = 80, 70
    for i,(lab,net) in enumerate(rows):
        y = y0+i*dy; sx = 80
        s.append(f'<text x="{sx-8}" y="{y+5}" font-size="13" text-anchor="end" font-weight="bold">{lab}</text>')
        s.append(f'<rect x="{sx}" y="{y-14}" width="46" height="28" rx="4" fill="#f2e6c2" stroke="#b08400"/>')
        for k in range(5):
            col = "#caa000" if k%2==0 else "#444"; xx=sx+8+k*7
            s.append(f'<line x1="{xx}" y1="{y-10}" x2="{xx}" y2="{y+10}" stroke="{col}" stroke-width="2"/>')
        s.append(f'<text x="{sx+23}" y="{y+25}" font-size="9" fill="#b08400" text-anchor="middle">carbon pill</text>')
        rx = sx+46
        s.append(f'<line x1="{rx}" y1="{y}" x2="{rx+30}" y2="{y}" stroke="#000"/>')
        s.append(f'<rect x="{rx+30}" y="{y-7}" width="34" height="14" fill="#fff" stroke="#000"/>')
        s.append(f'<text x="{rx+47}" y="{y-10}" font-size="10" text-anchor="middle">R{15+i} 330Ω</text>')
        s.append(f'<line x1="{rx+64}" y1="{y}" x2="{jx}" y2="{y}" stroke="#000"/>')
        s.append(f'<text x="{(rx+64+jx)/2}" y="{y-6}" font-size="10" fill="#b08400" text-anchor="middle">{net}</text>')
        s.append(f'<text x="{jx+6}" y="{y+4}" font-size="11">{i+1} {net}</text>')
        s.append(f'<line x1="{sx}" y1="{y}" x2="50" y2="{y}" stroke="#000"/>')
        s.append(f'<line x1="50" y1="{y}" x2="50" y2="{y0+5*dy-10}" stroke="#000"/>')
    gy = y0+5*dy-10
    s.append(f'<line x1="50" y1="{gy}" x2="{jx}" y2="{gy}" stroke="#000"/>')
    s.append(f'<text x="{jx+6}" y="{gy+4}" font-size="11">6 GND</text>')
    s.append(f'<line x1="50" y1="{gy}" x2="50" y2="{gy+18}" stroke="#000"/>')
    for w,yy in [(18,0),(12,4),(6,8)]:
        s.append(f'<line x1="{50-w/2}" y1="{gy+18+yy}" x2="{50+w/2}" y2="{gy+18+yy}" stroke="#000"/>')
    s.append(f'<rect x="60" y="{H-72}" width="640" height="54" fill="#f7f7f7" stroke="#aaa"/>')
    s.append(f'<text x="70" y="{H-52}" font-size="11" fill="#333">Each BTN_x → nRF52 P1.10–P1.14 GPIO, internal pull-up, idle HIGH. Press shorts pill → GND (active-LOW).</text>')
    s.append(f'<text x="70" y="{H-36}" font-size="11" fill="#333">330 Ω series (R15–R19) limits ESD/contact current. Contact R &lt;100 Ω (carbon). All pins wake-capable.</text>')
    s.append('</svg>')
    open(os.path.join(OUT, "keypad-schematic.svg"), "w", encoding="utf-8").write("".join(s))

contact_pcb(); schematic()
print("wrote contact-pcb.svg, keypad-schematic.svg")
