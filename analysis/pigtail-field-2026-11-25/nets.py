"""Print the nets on the charger's mode and limit pins and on J1 (the M11 pigtail header), from a
KiCad netlist exported with: kicad-cli sch export netlist --format kicadsexpr -o main-board.net
Run: py -3 analysis/pigtail-field-2026-11-25/nets.py analysis/pigtail-field-2026-11-25/main-board.net"""
import re
import sys

text = open(sys.argv[1], encoding="utf-8").read()
nets = {}
for block in re.split(r"\(net\s*\n", text.split("(nets", 1)[1])[1:]:
    name = re.search(r'\(name "([^"]*)"\)', block).group(1)
    nets[name] = re.findall(r'\(node\s+\(ref "([^"]+)"\)\s+\(pin "([^"]+)"\)(?:\s+\(pinfunction "([^"]*)"\))?', block)
WANT = {("U10", p) for p in ("5", "6", "12", "16")} | {("J1", str(p)) for p in range(1, 9)}
refs = set(sys.argv[2:])                             # more parts whose every net is printed
for name, nodes in sorted(nets.items()):
    hit = [n for n in nodes if (n[0], n[1]) in WANT or n[0] in refs]
    if hit:
        print(f"{name}: " + ", ".join(f"{r}.{p}{'(' + f + ')' if f else ''}" for r, p, f in nodes))
