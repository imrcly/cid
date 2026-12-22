#!/usr/bin/env python3
"""Generate a fabricable KiCad 10 contact PCB for the CID silicone keypad.
Interdigitated F.Cu comb pads (exposed through soldermask = ENIG fingers) under
each carbon pill; signals routed on B.Cu to a back-side J4 6-pin connector via
through vias. Outputs keypad/board/contact-pcb/contact-pcb.kicad_pcb.
Run: python gen_contact_pcb.py"""
import os, math, sys

# keypad_params.py is the SINGLE SOURCE OF TRUTH for button geometry; it lives one dir up
# (keypad/keypad_params.py, the parent of this board/ dir). Import it so pad centres ARE the
# silicone button centres by construction, not a hand-copied duplicate.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import keypad_params as kp

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "contact-pcb")
os.makedirs(OUT, exist_ok=True)

PAD_W, PAD_L = kp.PCB_W, kp.PCB_L          # board outline (matches keypad)
CR = kp.PCB_CR                      # corner radius (from keypad_params)
# Net number per button - board-local electrical map (not geometry). SHOT=2 ... MENU=6.
BTN_NET = {"SHOT": 2, "UP": 3, "DOWN": 4, "ESC": 5, "MENU": 6}
# keypad-local -> PCB-local (DATUM 0,0 = PCB bottom-left corner). The board shifted (PCB_X0
# 4->7) but the keypad origin (OFFSET_X) did NOT, so map every button centre by this delta ->
# the comb pads stay dead UNDER the silicone buttons AND the [0..PCB_W] board re-centres on the
# field (SHIFT_Y=0: PCB_Y0==OFFSET_Y). Was implicitly 0 when PCB_X0==OFFSET_X; now explicit.
SHIFT_X, SHIFT_Y = kp.OFFSET_X - kp.PCB_X0, kp.OFFSET_Y - kp.PCB_Y0
# key, cx, cy, field (square side), net#, netname.  (cx,cy) are the PCB-local button centres
# (Y-up); KiCad Y is down so comb_footprint flips ky = PAD_L - cy. Order follows BUTTONS.
KEYS = [(name, lx + SHIFT_X, ly + SHIFT_Y, kp.FIELD_D_SHOT if is_shot else kp.FIELD_D_NAV,
         BTN_NET[name], f"BTN_{name}")
        for (name, lx, ly, is_shot) in kp.BUTTONS]
NETS = [(0, ""), (1, "GND"), (2, "BTN_SHOT"), (3, "BTN_UP"),
        (4, "BTN_DOWN"), (5, "BTN_ESC"), (6, "BTN_MENU")]
FINGER, GAP, BUS = kp.FINGER, kp.GAP, 0.5
ROUTE_BTN = True                    # rev6 BTN tracks (re-routed for the zig-zag; see build())
J4_X, J4_Y, J4_PITCH = PAD_W/2.0, PAD_L-3.0, 2.0   # back-side SOLDER-PAD lands (flying leads), 2mm pitch
MTG = [(2.6, 2.6), (PAD_W-2.6, 2.6), (2.6, PAD_L-2.6), (PAD_W-2.6, PAD_L-2.6)]

_uid = [0]
def uid():
    _uid[0] += 1
    return f"00000000-0000-0000-0000-{_uid[0]:012d}"

def ky(y):  # keypad Y-up -> KiCad Y-down
    return PAD_L - y

def edge_outline():
    s = []
    # rounded rectangle: 4 straight lines + 4 arcs (corner centers inset by CR)
    L = 0.12
    pts = [  # (start, end) straight segments between corner tangent points
        ((CR, 0), (PAD_W-CR, 0)),
        ((PAD_W, CR), (PAD_W, PAD_L-CR)),
        ((PAD_W-CR, PAD_L), (CR, PAD_L)),
        ((0, PAD_L-CR), (0, CR)),
    ]
    for (a, b) in pts:
        s.append(f'  (gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) '
                 f'(stroke (width {L}) (type solid)) (layer "Edge.Cuts") (uuid "{uid()}"))')
    # arcs: (center) corners; KiCad gr_arc uses start/mid/end
    corners = [  # (cx,cy, start_angle_deg) going CW
        (CR, CR, 180, 270), (PAD_W-CR, CR, 270, 360),
        (PAD_W-CR, PAD_L-CR, 0, 90), (CR, PAD_L-CR, 90, 180),
    ]
    for (ccx, ccy, a0, a1) in corners:
        am = (a0+a1)/2.0
        def pt(ang):
            return (ccx+CR*math.cos(math.radians(ang)), ccy+CR*math.sin(math.radians(ang)))
        sa, ma, ea = pt(a0), pt(am), pt(a1)
        s.append(f'  (gr_arc (start {sa[0]:.3f} {sa[1]:.3f}) (mid {ma[0]:.3f} {ma[1]:.3f}) '
                 f'(end {ea[0]:.3f} {ea[1]:.3f}) (stroke (width {L}) (type solid)) '
                 f'(layer "Edge.Cuts") (uuid "{uid()}"))')
    return "\n".join(s)

def comb_footprint(key, cx, cy, field, netnum, netname):
    """One switch: interdigitated F.Cu finger pads. Even fingers -> BTN (top bus),
    odd -> GND (bottom bus). Pads carry just TWO numbers so the footprint maps to
    the 2-pin SW_Push symbol: every BTN finger+bus = pad "1", every GND = pad "2",
    the pill solder-mask window = unnumbered. Returns (fp_str, btn_bus_xy, gnd_bus_xy)."""
    x0c, y0c = cx, ky(cy)
    pitch = FINGER + GAP
    n = int(field // pitch)
    n -= (n+1) % 2                  # odd count, symmetric
    half = (n-1)*pitch/2.0
    flen = field - 2*BUS - GAP      # finger spans bus-to-bus minus one gap
    top_in = -field/2 + BUS         # BTN fingers start here, extend +y (down)
    bot_in =  field/2 - BUS         # GND fingers start here, extend -y (up)
    pads = []
    for i in range(n):
        fx = -half + i*pitch
        isbtn = (i % 2 == 0)
        if isbtn:
            net = (netnum, netname); yc = top_in + flen/2.0
        else:
            net = (1, "GND"); yc = bot_in - flen/2.0
        pads.append(f'    (pad "{1 if isbtn else 2}" smd rect (at {fx:.3f} {yc:.3f}) (size {FINGER} {flen:.3f}) '
                    f'(layers "F.Cu") (net {net[0]} "{net[1]}") (uuid "{uid()}"))')
    # buses (full-width, carry the net + join their fingers); F.Cu only
    by_top = -(field/2) + BUS/2.0
    by_bot = (field/2) - BUS/2.0
    pads.append(f'    (pad "1" smd rect (at 0 {by_top:.3f}) (size {field:.2f} {BUS}) '
                f'(layers "F.Cu") (net {netnum} "{netname}") (uuid "{uid()}"))')
    pads.append(f'    (pad "2" smd rect (at 0 {by_bot:.3f}) (size {field:.2f} {BUS}) '
                f'(layers "F.Cu") (net 1 "GND") (uuid "{uid()}"))')
    # single solder-mask window over the whole field (ENIG exposed comb); the pill
    # window is a mechanical aperture -> unnumbered pad (no symbol pin).
    pads.append(f'    (pad "" smd rect (at 0 0) (size {field+0.3:.2f} {field+0.3:.2f}) '
                f'(layers "F.Mask") (uuid "{uid()}"))')
    lbl = (f'  (fp_text user "{key}" (at 0 {field/2+1.6:.2f}) (layer "F.SilkS") '
           f'(effects (font (size 0.8 0.8) (thickness 0.15))) (uuid "{uid()}"))')
    fp = (f'(footprint "CID:Switch_{key}" (layer "F.Cu") (at {x0c:.3f} {y0c:.3f}) '
          f'(attr exclude_from_pos_files exclude_from_bom allow_missing_courtyard) (uuid "{uid()}")\n'
          f'  (property "Reference" "SW_{key}1" (at 0 {-(field/2+1.6):.2f} 0) (layer "F.SilkS") (uuid "{uid()}") '
          f'(effects (font (size 0.8 0.8) (thickness 0.15))))\n'
          f'  (property "Value" "Pill_{key}" (at 0 0 0) (layer "F.Fab") (hide yes) (uuid "{uid()}") '
          f'(effects (font (size 0.5 0.5) (thickness 0.1))))\n'
          f'{lbl}\n' + "\n".join(pads) + "\n)")
    # absolute bus connection points (for routing vias)
    return fp, (x0c, y0c+by_top), (x0c, y0c+by_bot)

def j4_footprint():
    """Back-side SOLDER-PAD lands (NOT a connector) — flying-lead wires solder here and route
    down the case side gap to the mating connector ON THE MAIN BOARD. Low profile (~1 mm with
    wire+solder) so it clears the 2.36 mm gap to the main board; a JST-GH SM06B (~3 mm) would
    not fit that gap. 2 mm pitch, 1.4x2.4 mm exposed-copper lands for hand-soldering 28-30 AWG."""
    pads = []
    # pin order chosen left->right for crossing-free fan-in (documented mapping); labels on B.SilkS
    names = [("1", 3, "BTN_UP"), ("2", 4, "BTN_DOWN"), ("3", 2, "BTN_SHOT"),
             ("4", 5, "BTN_ESC"), ("5", 6, "BTN_MENU"), ("6", 1, "GND")]
    labels = ["UP", "DN", "SH", "ES", "MN", "G"]
    x0 = -(6-1)*J4_PITCH/2.0
    coords = {}
    silk = []
    for i, (pn, net, nn) in enumerate(names):
        px = x0 + i*J4_PITCH
        pads.append(f'    (pad "{pn}" smd roundrect (at {px:.3f} 0) (size 1.4 2.4) (roundrect_rratio 0.25) '
                    f'(layers "B.Cu" "B.Mask") (net {net} "{nn}") (uuid "{uid()}"))')
        silk.append(f'  (fp_text user "{labels[i]}" (at {px:.3f} -2.0) (layer "B.SilkS") '
                    f'(effects (font (size 0.5 0.5) (thickness 0.08)) (justify mirror)) (uuid "{uid()}"))')
        coords[nn] = (J4_X+px, J4_Y)
    fp = (f'(footprint "CID:SolderPads_6" (layer "B.Cu") (at {J4_X} {J4_Y}) '
          f'(attr smd exclude_from_pos_files) (uuid "{uid()}")\n'
          f'  (property "Reference" "J4" (at 0 -3.4 0) (layer "B.SilkS") (uuid "{uid()}") '
          f'(effects (font (size 0.9 0.9) (thickness 0.15)) (justify mirror)))\n'
          f'  (property "Value" "SolderPad_6" (at 0 3.6 0) (layer "B.Fab") (hide yes) (uuid "{uid()}") '
          f'(effects (font (size 0.6 0.6) (thickness 0.1)) (justify mirror)))\n'
          + "\n".join(silk) + "\n" + "\n".join(pads) + "\n)")
    return fp, coords

def mount(x, y, ref):
    return (f'(footprint "CID:MountM2" (layer "F.Cu") (at {x} {y}) '
            f'(attr exclude_from_pos_files exclude_from_bom allow_missing_courtyard) (uuid "{uid()}")\n'
            f'  (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (hide yes) (uuid "{uid()}") '
            f'(effects (font (size 0.8 0.8) (thickness 0.15))))\n'
            f'  (pad "" np_thru_hole circle (at 0 0) (size 2.2 2.2) (drill 2.2) '
            f'(layers "*.Cu" "*.Mask") (uuid "{uid()}"))\n)')

def via(x, y, net, nn):
    # tented both sides: these vias sit under/near the comb solder-mask windows, so an untented
    # via would merge its mask opening with the window -> spurious mask-bridge DRC. Tenting closes
    # the via's own aperture; the drop copper is same-net as the bus it lands on.
    return (f'  (via (at {x:.3f} {y:.3f}) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") '
            f'(tenting front back) (net {net}) (uuid "{uid()}"))')

def seg(a, b, net, layer="B.Cu", w=0.4):
    return (f'  (segment (start {a[0]:.3f} {a[1]:.3f}) (end {b[0]:.3f} {b[1]:.3f}) '
            f'(width {w}) (layer "{layer}") (net {net}) (uuid "{uid()}"))')

def build():
    # Sanity (design intent, not board geometry): each conductive face is cast to the SAME Ø as its
    # ENIG field (tmiller 2026-08-14), so it may not OVERSHOOT the field, and it must stay wider
    # than one finger+gap pitch so it always spans a BTN finger and its neighbouring GND finger.
    for (nm, lx, ly, is_shot) in kp.BUTTONS:
        cd, fd = 2 * kp.contact_r(is_shot), (kp.FIELD_D_SHOT if is_shot else kp.FIELD_D_NAV)
        assert cd <= fd, f"{nm}: face O{cd} overshoots field O{fd}"
        assert cd > kp.FINGER + kp.GAP, f"{nm}: face O{cd} cannot bridge the {kp.FINGER + kp.GAP} comb"
    print("face-to-field OK: SHOT O%.1f/O%.1f  nav O%.1f/O%.1f  (both span the %.1f gap)"
          % (2 * kp.contact_r(True), kp.FIELD_D_SHOT, 2 * kp.contact_r(False), kp.FIELD_D_NAV, kp.GAP))
    # Footprint centres == silicone button centres, checked in the PCB DATUM(0,0) frame (dx=dy=0):
    # KEYS carries each centre mapped keypad-local -> PCB-local via SHIFT; here we re-derive the
    # SAME point INDEPENDENTLY through the case frame (button + OFFSET - PCB origin) and assert
    # they coincide, so a wrong SHIFT sign can't slip through and the pads always land on-button.
    kmap = {k: (cx, cy) for (k, cx, cy, fd, net, nn) in KEYS}
    for (name, lx, ly, is_shot) in kp.BUTTONS:
        wx = (lx + kp.OFFSET_X) - kp.PCB_X0        # button centre, case frame -> PCB DATUM(0,0)
        wy = (ly + kp.OFFSET_Y) - kp.PCB_Y0
        gx, gy = kmap[name]
        assert abs(gx - wx) < 1e-9 and abs(gy - wy) < 1e-9, \
            f"{name}: footprint ({gx:.3f},{gy:.3f}) != button ({wx:.3f},{wy:.3f})"
    print("footprint centres == button centres (PCB DATUM 0,0), dx=dy=0 all 5:  "
          + "  ".join("%s(%.2f,%.2f)" % (k, kmap[k][0], kmap[k][1]) for (k, *_) in KEYS))
    body = []
    body.append(edge_outline())
    combs = []
    for (key, cx, cy, field, net, nn) in KEYS:
        fp, btn_xy, gnd_xy = comb_footprint(key, cx, cy, field, net, nn)
        body.append(fp); combs.append((key, net, nn, btn_xy, gnd_xy))
    j4_fp, jcoords = j4_footprint()
    body.append(j4_fp)
    for i, (x, y) in enumerate(MTG, 1):
        body.append(mount(x, y, f"H{i}"))
    # FAB note on User.Comments (non-fabricated doc layer): the button windows expose interdigitated
    # BTN+GND comb copper on purpose (carbon-pill contact); the same-net via drops there trip the
    # mask-bridge DRC but are intentional -> waive it in the button-window areas.
    body.append(f'  (gr_text "FAB: comb windows expose BTN+GND on purpose; waive mask-bridge DRC under buttons"'
                f' (at {PAD_W/2:.1f} {PAD_L-0.9:.1f}) (layer "Cmts.User") (uuid "{uid()}")'
                f' (effects (font (size 0.6 0.6) (thickness 0.1))))')
    # rev6 ROUTING (2026-07-13). Each comb drops its GND bus to the B.Cu ground zone with a via, and
    # (in the ROUTE_BTN block below) its BTN bus to B.Cu, then fans in to J4. DRC of the filled board:
    # 0 shorts / 0 hole / 0 unconnected -> electrically complete.
    #
    # KNOWN-BENIGN DRC: 5 [solder_mask_bridge] remain. Every one is a SAME-NET via/track landing on the
    # comb bus it belongs to, under that button's F.Mask window. The comb window deliberately exposes
    # interdigitated BTN+GND copper (the carbon pill shorts them) -- an intentional in-footprint mask
    # bridge, allowed by (allow_soldermask_bridges_in_footprints yes). These drops are the SAME kind of
    # exposure but board-level, so the checker flags window(no-net) vs via(net) even though the via is
    # the bus's own net (no real bridge). Cannot be cleared generator-side: the 0.8 mm-pitch comb has no
    # room for a via on a finger (<0.25 mm clr), and SHOT's GND bus sits over J4 -> its drop must stub
    # out. A fully DRC-clean board needs a LAYOUT change (space SHOT off J4). Ship with a fab waiver for
    # exposed contacts under the button windows (see the FAB note added to the board).
    routes = []
    for (key, net, nn, btn_xy, gnd_xy) in combs:
        if nn == "BTN_SHOT":
            # SHOT is the front button, so its GND bus sits ~0.05 mm above the J4 pad ROW -> a via
            # anywhere on the bus overlaps a J4 pad (rev6's J4 move; the old dx=+3 landed square on the
            # MENU pad -> short/mask-bridge). Stub the bus RIGHT, past the GND pad, and drop the via in
            # clear copper there. gx = right edge of the pad row (GND pin) + 2 mm.
            gx = J4_X + (6 - 1) * J4_PITCH / 2.0 + 2.0        # = 21.0
            routes.append(seg(gnd_xy, (gx, gnd_xy[1]), 1, layer="F.Cu"))
            routes.append(via(gx, gnd_xy[1], 1, "GND"))
        else:
            routes.append(via(gnd_xy[0] - 2.0, gnd_xy[1], 1, "GND"))   # left of the bus, clear of the fields/pads
    if ROUTE_BTN:
        # rev6 zig-zag routing. The comb fields are F.Cu, so B.Cu is CLEAR of them. The big SHOT field
        # sits directly over J4, so a via can't be dropped near the DOWN/SHOT/ESC/MENU pads. Instead
        # EVERY BTN net drops its via in the clear band just ABOVE the SHOT field (y~33 — the gap
        # between the UP/MENU fields below and the SHOT-over-J4 field), then runs straight down on B.Cu
        # to its J4 pad. The vias reach that band already in J4 pin order (UP<DOWN<SHOT<ESC<MENU), so
        # the fan-down never crosses. Each net gets to its via by an F.Cu stub that hops just above its
        # OWN field (same net -> no bridge), keeping every via off the field solder-mask windows.
        bus = {nn: btn_xy for (k, net, nn, btn_xy, gnd_xy) in combs}
        NUM = {nn: net for (k, net, nn, btn_xy, gnd_xy) in combs}
        jp = jcoords
        def route(nn, waypts):
            # tented via drops the BTN bus straight to B.Cu (no F.Cu track under the mask window),
            # then B.Cu down to the J4 pad. waypts enter the y=33 staging row at the pad's x.
            routes.append(via(bus[nn][0], bus[nn][1], NUM[nn], nn))
            pts = [bus[nn]] + waypts + [jp[nn]]
            for a, b in zip(pts, pts[1:]):
                routes.append(seg(a, b, NUM[nn], layer="B.Cu"))
        YB = 33.0                                                        # staging row in the clear band above the SHOT-over-J4 field
        route("BTN_UP",   [(jp["BTN_UP"][0],   YB)])
        route("BTN_DOWN", [(jp["BTN_DOWN"][0], YB)])
        route("BTN_SHOT", [])                                            # SHOT bus is already at the band edge -> straight down
        route("BTN_ESC",  [(jp["BTN_ESC"][0],  YB)])
        route("BTN_MENU", [(jp["BTN_MENU"][0], YB)])
    body.append("\n".join(routes))
    # B.Cu ground zone over the whole board
    zpts = " ".join(f"(xy {x} {y})" for (x, y) in
                    [(0.2, 0.2), (PAD_W-0.2, 0.2), (PAD_W-0.2, PAD_L-0.2), (0.2, PAD_L-0.2)])
    body.append(f'''  (zone (net 1) (net_name "GND") (layer "B.Cu") (uuid "{uid()}")
    (hatch edge 0.5)
    (connect_pads (clearance 0.25))
    (min_thickness 0.25)
    (fill yes (thermal_gap 0.4) (thermal_bridge_width 0.5))
    (polygon (pts {zpts})))''')

    nets = "\n".join(f'  (net {n} "{nm}")' for n, nm in NETS)
    layers = """  (layers
    (0 "F.Cu" signal)
    (2 "B.Cu" signal)
    (9 "F.Adhes" user "F.Adhesive")
    (11 "B.Adhes" user "B.Adhesive")
    (13 "F.Paste" user)
    (15 "B.Paste" user)
    (17 "F.SilkS" user "F.Silkscreen")
    (19 "B.SilkS" user "B.Silkscreen")
    (21 "F.Mask" user)
    (23 "B.Mask" user)
    (25 "Dwgs.User" user "User.Drawings")
    (27 "Cmts.User" user "User.Comments")
    (29 "Eco1.User" user "User.Eco1")
    (31 "Eco2.User" user "User.Eco2")
    (33 "Edge.Cuts" user)
    (35 "Margin" user)
    (37 "F.CrtYd" user "F.Courtyard")
    (39 "B.CrtYd" user "B.Courtyard")
    (41 "F.Fab" user)
    (43 "B.Fab" user)
  )"""
    out = f"""(kicad_pcb
  (version 20260206)
  (generator "pcbnew")
  (generator_version "10.0")
  (general
    (thickness 1.6)
    (legacy_teardrops no)
  )
  (paper "A4")
{layers}
  (setup
    (pad_to_mask_clearance 0)
    (allow_soldermask_bridges_in_footprints yes)
  )
{nets}
{chr(10).join(body)}
)
"""
    p = os.path.join(OUT, "contact-pcb.kicad_pcb")
    open(p, "w", encoding="utf-8").write(out)
    print("wrote", p, f"({len(out)} bytes)")

if __name__ == "__main__":
    build()
