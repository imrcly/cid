"""
Generate the contact-PCB KiCad schematic (contact-pcb.kicad_sch) to MATCH the
hand-authored contact-pcb.kicad_pcb. The board was laid out directly (no schematic
source), so this re-creates the logical schematic of record:

  5 carbon-pill momentary contacts (SHOT/UP/DOWN/ESC/MENU): each = a 2-terminal
  switch, BTN_x <-> GND (the pill bridges the BTN comb to the GND comb).
  J4 = 6 back-side SOLDER-PAD lands (flying leads; connector is on the main board):
       1=BTN_UP 2=BTN_DOWN 3=BTN_SHOT 4=BTN_ESC 5=BTN_MENU 6=GND.
  4x M2 mounting holes. GND + one PWR_FLAG for a clean ERC.

Symbol graphics are embedded straight from KiCad's installed standard libraries so
the file always opens cleanly. Footprints assigned to the same CID:* footprints the
PCB uses, so Tools > Update PCB From Schematic reconciles 1:1.

    python keypad/board/gen_contact_sch.py
Then validate:  kicad-cli sch erc / export svg.
"""
import re, os, uuid, math

def snap(v):                      # snap to 50-mil (1.27 mm) connection grid
    return round(round(v / 1.27) * 1.27, 4)

LIBDIR = r"C:/Program Files/KiCad/10.0/share/kicad/symbols"
OUT = os.path.join(os.path.dirname(__file__), "contact-pcb", "contact-pcb.kicad_sch")
ROOT_UUID = "c311254f-4c73-4811-96a9-cfcd172747c2"   # keep the existing sheet uuid
PROJECT = "contact-pcb"


def _block(src, start):
    """Return the balanced-paren block beginning at index `start`."""
    d = 0
    for j in range(start, len(src)):
        if src[j] == '(':
            d += 1
        elif src[j] == ')':
            d -= 1
            if d == 0:
                return src[start:j + 1]
    raise ValueError("unbalanced")


def read_symbol(lib, name):
    src = open(os.path.join(LIBDIR, lib + ".kicad_sym"), encoding="utf-8").read()
    m = re.search(r'\(symbol "%s"' % re.escape(name), src)
    return _block(src, m.start())


def pin_tips(symblock):
    """[(number, x, y, angle)] connection points from a symbol definition."""
    res = []
    for pm in re.finditer(r'\(pin\b', symblock):
        pb = _block(symblock, pm.start())
        at = re.search(r'\(at (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)\)', pb)
        num = re.search(r'\(number "([^"]+)"', pb)
        if at and num:
            res.append((num.group(1), float(at.group(1)), float(at.group(2)), float(at.group(3))))
    return res


# ---- pull the standard symbols we use, re-id them as "Lib:Name" -------------
SYMS = {
    "Switch:SW_Push":            read_symbol("Switch", "SW_Push"),
    "Connector_Generic:Conn_01x06": read_symbol("Connector_Generic", "Conn_01x06"),
    "power:GND":                 read_symbol("power", "GND"),
    "power:PWR_FLAG":            read_symbol("power", "PWR_FLAG"),
    "Mechanical:MountingHole":   read_symbol("Mechanical", "MountingHole"),
}
PINS = {libid: pin_tips(blk) for libid, blk in SYMS.items()}


def reid(libid, blk):
    name = libid.split(":", 1)[1]
    return blk.replace('(symbol "%s"' % name, '(symbol "%s"' % libid, 1)


_NS = uuid.UUID("5f3e9b2a-1111-4000-8000-000000000000")  # fixed namespace
_ctr = [0]
def uid():                       # deterministic (stable across regens -> no PCB-link churn)
    _ctr[0] += 1
    return str(uuid.uuid5(_NS, "n%d" % _ctr[0]))
def sym_uuid(ref):               # symbol UUID the PCB footprint's (path) points at
    return str(uuid.uuid5(_NS, "sym:" + ref))


def abs_pin(ix, iy, px, py):
    # rotation 0: KiCad mirrors symbol-Y when placing -> (ix+px, iy-py)
    return (round(ix + px, 4), round(iy - py, 4))


parts = []   # symbol instance S-expr
wires = []
labels = []


def place(libid, ref, value, footprint, ix, iy, netmap, hide_value=False):
    """netmap: {pin_number: net_name or None}. Drops a global label at each
    connected pin tip (coincident label = electrical connection)."""
    refprop_y = iy - 7.62
    valprop_y = iy + 7.62
    body = [
        '\t(symbol',
        '\t\t(lib_id "%s")' % libid,
        '\t\t(at %g %g 0)' % (ix, iy),
        '\t\t(unit 1)',
        '\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(dnp no)',
        '\t\t(uuid "%s")' % sym_uuid(ref),
        '\t\t(property "Reference" "%s" (at %g %g 0) (effects (font (size 1.27 1.27))))' % (ref, ix + 5.08, refprop_y),
        '\t\t(property "Value" "%s" (at %g %g 0) (effects (font (size 1.27 1.27))%s))' % (
            value, ix + 5.08, valprop_y, ' (hide yes)' if hide_value else ''),
        '\t\t(property "Footprint" "%s" (at %g %g 0) (effects (font (size 1.27 1.27)) (hide yes)))' % (footprint, ix, iy),
        '\t\t(property "Datasheet" "~" (at %g %g 0) (effects (font (size 1.27 1.27)) (hide yes)))' % (ix, iy),
    ]
    for num, px, py, ang in PINS[libid]:
        body.append('\t\t(pin "%s" (uuid "%s"))' % (num, uid()))
    body.append('\t\t(instances (project "%s" (path "/%s" (reference "%s") (unit 1))))' % (PROJECT, ROOT_UUID, ref))
    body.append('\t)')
    parts.append("\n".join(body))
    # connections: short wire stub from each pin tip outward, label at the end
    STUB = 5.08
    for num, px, py, ang in PINS[libid]:
        net = netmap.get(num)
        if not net:
            continue
        tx, ty = abs_pin(ix, iy, px, py)
        # `ang` points INTO the body; outward = opposite, then schematic Y-flip
        dx = -math.cos(math.radians(ang)); dy = math.sin(math.radians(ang))
        ex, ey = snap(tx + STUB * dx), snap(ty + STUB * dy)
        wires.append('\t(wire (pts (xy %g %g) (xy %g %g)) (stroke (width 0) (type default)) (uuid "%s"))'
                     % (tx, ty, ex, ey, uid()))
        # orient the label flag back toward the pin
        if abs(dx) >= abs(dy):
            lang = 0 if dx > 0 else 180
        else:
            lang = 90 if dy < 0 else 270
        labels.append(
            '\t(global_label "%s" (shape input) (at %g %g %d) (effects (font (size 1.27 1.27)) (justify left)) (uuid "%s"))'
            % (net, ex, ey, lang, uid()))


# ---- place parts -----------------------------------------------------------
# ref carries a trailing digit (KiCad-valid; otherwise KiCad re-annotates SW_SHOT->SW_SHOT1
# and breaks the footprint link). footprint = the inline CID:Switch_* on the board.
KEYS = [("SW_SHOT1", "SHOT", "BTN_SHOT", "Switch_SHOT"),
        ("SW_UP1",   "UP",   "BTN_UP",   "Switch_UP"),
        ("SW_DOWN1", "DOWN", "BTN_DOWN", "Switch_DOWN"),
        ("SW_ESC1",  "ESC",  "BTN_ESC",  "Switch_ESC"),
        ("SW_MENU1", "MENU", "BTN_MENU", "Switch_MENU")]
y = 31.75
for ref, val, net, fp in KEYS:
    place("Switch:SW_Push", ref, val, "CID:" + fp, 63.5, y, {"1": net, "2": "GND"})
    y += 20.32

# J4 connector: pin1..6
J4_NET = {"1": "BTN_UP", "2": "BTN_DOWN", "3": "BTN_SHOT", "4": "BTN_ESC", "5": "BTN_MENU", "6": "GND"}
place("Connector_Generic:Conn_01x06", "J4", "SolderPad_6", "CID:SolderPads_6", 152.4, 60.96, J4_NET, hide_value=True)

# mounting holes (no electrical net), grid-aligned
for i, (hx, hy) in enumerate([(177.8, 109.22), (190.5, 109.22), (177.8, 121.92), (190.5, 121.92)], 1):
    place("Mechanical:MountingHole", "H%d" % i, "MountingHole", "CID:MountM2", hx, hy, {})

# GND power symbol + one PWR_FLAG so ERC sees GND driven (both tie to the GND net)
place("power:GND", "#GND01", "GND", "", 88.9, 129.54, {"1": "GND"}, hide_value=True)
place("power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 76.2, 129.54, {"1": "GND"}, hide_value=True)

# ---- assemble file ---------------------------------------------------------
libsym = "\n".join(reid(k, v) for k, v in SYMS.items())
doc = f"""(kicad_sch
\t(version 20260306)
\t(generator "gen_contact_sch.py")
\t(generator_version "10.0")
\t(uuid "{ROOT_UUID}")
\t(paper "A4")
\t(title_block
\t\t(title "CID Keypad Contact PCB")
\t\t(rev "A")
\t\t(comment 1 "Carbon-pill momentary contacts -> J4 (active-low to GND)")
\t)
\t(lib_symbols
{libsym}
\t)
{chr(10).join(parts)}
{chr(10).join(wires)}
{chr(10).join(labels)}
\t(sheet_instances
\t\t(path "/" (page "1"))
\t)
\t(embedded_fonts no)
)
"""
os.makedirs(os.path.dirname(OUT), exist_ok=True)
open(OUT, "w", encoding="utf-8").write(doc)
print("wrote", OUT)
print("parts:", len(parts), "labels:", len(labels))
