"""Return-path probe for chosen nets (KiCad pcbnew API).

For each net: routed length per copper layer, and for every via on the net the distance to the
nearest GND via and to the nearest capacitor pad pair bridging GND and +3V3 (the path a return
current takes when the signal swaps from an In1-GND reference to the In2-+3V3 reference).

usage: "C:/Program Files/KiCad/10.0/bin/python.exe" return_path.py board.kicad_pcb NET [NET ...]
"""
import math
import sys

import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
mm = pcbnew.ToMM


def dist(a, b):
    return math.hypot(mm(a.x - b.x), mm(a.y - b.y))


gnd_vias = [t.GetPosition() for t in board.GetTracks()
            if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND"]
bridge_caps = []  # (ref, centre) of capacitors with one pad on GND and one on +3V3
for fp in board.GetFootprints():
    if fp.GetReference().startswith("C"):
        nets = {p.GetNetname() for p in fp.Pads()}
        if nets == {"GND", "+3V3"}:
            bridge_caps.append((fp.GetReference(), fp.GetPosition()))

for name in sys.argv[2:]:
    per_layer, vias = {}, []
    for t in board.GetTracks():
        if t.GetNetname() != name:
            continue
        if t.GetClass() == "PCB_VIA":
            vias.append(t.GetPosition())
        else:
            ly = board.GetLayerName(t.GetLayer())
            per_layer[ly] = per_layer.get(ly, 0.0) + mm(t.GetLength())
    print(f"{name}: " + ", ".join(f"{k} {v:.1f} mm" for k, v in sorted(per_layer.items())) + f", {len(vias)} via(s)")
    for v in vias:
        g = min(dist(v, p) for p in gnd_vias)
        ref, c = min(bridge_caps, key=lambda rc: dist(v, rc[1]))
        print(f"   via ({mm(v.x):.2f}, {mm(v.y):.2f}): nearest GND via {g:.2f} mm, nearest GND/+3V3 cap {ref} {dist(v, c):.2f} mm")
