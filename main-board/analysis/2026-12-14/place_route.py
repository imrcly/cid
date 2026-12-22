"""Place and route C35 and test points TP1-TP8, and add the connector labels, on the open main board over KiCad IPC (kipy).

usage (WSL): ~/kipy-venv/bin/python place_route.py place|route     (positions in mm; saves nothing)
"""
import copy
import sys
import time

from kipy import KiCad
from kipy.board_types import BoardText, Track, Via
from kipy.geometry import Angle, Vector2
from kipy.proto.board.board_types_pb2 import BoardLayer as L

ROW, LABEL = 157.0, 158.5
TP = {"TP4": (107.9, ROW), "TP5": (111.3, ROW), "TP1": (114.5, ROW), "TP2": (117.4, ROW), "TP3": (120.0, ROW),
      "TP6": (122.6, ROW), "TP7": (126.95, 117.9), "TP8": (126.95, 121.1)}
C35 = (118.95, 121.76)
F, B = L.BL_F_Cu, L.BL_B_Cu
SYS, DISP, GATE = "/Power/+SYS", "/MCU/+3V3_DISP", "Net-(Q1-G)"
VIAS = [("+3V3_LASER", 109.1, 153.08), ("+BATT", 113.6, 152.55), (DISP, 126.95, 115.71)]
TRACKS = [  # net, layer, width, points
    (GATE, F, .2, [(118.95, 121.28), (120.28, 121.28)]),
    ("+3V3", F, .2, [(118.95, 122.24), (120.28, 122.24)]),
    ("+3V3_LASER", F, .3, [(107.52, 153.08), (109.1, 153.08)]),
    ("+3V3_LASER", B, .3, [(109.1, 153.08), (109.1, 155.8), (107.9, ROW)]),
    ("VBUS", B, .3, [(112.399, 151.358), (112.399, 155.901), (111.3, ROW)]),
    ("+BATT", B, .3, [(113.6, 152.55), (114.5, 153.45), (114.5, ROW)]),
    (SYS, B, .3, [(117.489, 148.464), (117.78, 148.755), (117.78, 156.62), (117.4, ROW)]),
    ("+3V3", B, .3, [(119.15, 150.95), (119.15, 156.15), (120.0, ROW)]),
    (DISP, F, .3, [(125.36, 115.71), (126.95, 115.71)]),
    (DISP, B, .3, [(126.95, 115.71), (126.95, 117.9)]),
]
FRONT = [("J5 DISPLAY", 132.85, 116.2, 90), ("J4 KEYS", 132.85, 127.3, 90), ("J1 CHARGE", 132.85, 141.3, 90),
         ("J3 LASER", 101.6, 152.1, 90), ("BT1 BATTERY", 113.8, 160.7, 0),
         ("1", 124.06, 119.6, 0), ("1", 124.04, 129.74, 0), ("1", 125.08, 143.72, 0), ("1", 108.82, 150.2, 0),
         ("1", 111.1, 153.95, 0)]
BACK = [("LASER", 107.4, LABEL), ("VBUS", 111.3, LABEL), ("BATT", 114.5, LABEL), ("SYS", 117.4, LABEL),
        ("3V3", 120.0, LABEL), ("GND", 122.6, LABEL), ("DISP", 126.95, 119.5), ("GND", 126.95, 122.6)]


def at(x, y):
    return Vector2.from_xy(round(x * 1e6), round(y * 1e6))


k = KiCad(socket_path="ipc:///tmp/kicad/api.sock", timeout_ms=60000)
b = k.get_board()
assert b.name == "main-board.kicad_pcb", b.name
fp = {f.reference_field.text.value: f for f in b.get_footprints()}

if sys.argv[1] == "place":
    move = []
    for r, (x, y) in {**TP, "C35": C35}.items():
        f = fp[r]
        assert f.orientation.degrees == 0 and f.layer == F, f"{r} already placed"
        f.position, f.reference_field.visible = at(x, y), False
        move.append(f)
    c = b.begin_commit()
    b.update_items(move)
    b.push_commit(c, "place C35 and TP1-TP8")
    for f in move:
        r = f.reference_field.text.value
        b.clear_selection()
        b.add_to_selection(f)
        k.run_action("pcbnew.InteractiveEdit.rotateCw" if r == "C35" else "pcbnew.InteractiveEdit.flip")
        time.sleep(.5)
    b.clear_selection()
else:
    nets = {n.name: n for n in b.get_nets()}
    like = next(v for v in b.get_vias() if v.net.name == "VBUS")
    text = next(t for t in b.get_text() if t.value.startswith("CID MAIN"))
    new = []
    for net, x, y in VIAS:
        v = Via(copy.deepcopy(like.proto))
        v.proto.ClearField("id")
        v.position, v.net = at(x, y), nets[net]
        new.append(v)
    for net, layer, w, pts in TRACKS:
        for p, q in zip(pts, pts[1:]):
            t = Track()
            t.net, t.layer, t.start, t.end, t.width = nets[net], layer, at(*p), at(*q), round(w * 1e6)
            new.append(t)
    for s, x, y, a in FRONT + [(*i, 0) for i in BACK]:
        t = BoardText(copy.deepcopy(text.proto))
        t.proto.ClearField("id")
        front = (s, x, y, a) in FRONT
        t.value, t.position, t.layer = s, at(x, y), L.BL_F_SilkS if front else L.BL_B_SilkS
        t.attributes.angle, t.attributes.mirrored = a, not front
        new.append(t)
    c = b.begin_commit()
    made = b.create_items(new)
    b.push_commit(c, "route C35 and TP1-TP8, label the connectors")
    print("created", len(made), "of", len(new))

for f in b.get_footprints():
    r = f.reference_field.text.value
    if r in TP or r == "C35":
        print(r, "front" if f.layer == F else "back", f.position.x / 1e6, f.position.y / 1e6, f.orientation.degrees,
              f.reference_field.visible, [(p.number, p.net.name, p.position.x / 1e6, p.position.y / 1e6) for p in f.definition.pads])
