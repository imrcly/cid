#!/usr/bin/env python3
"""
What changed for assembly between the board sent to PCBWay (main-board.kicad_pcb.zip:
PCBWay_positions.csv + PCBWay_bom.csv) and the current main board.

    py -3 main-board/analysis/bom-delta-2026-11-23/assembly_delta.py

Current placement comes from `kicad-cli pcb export pos`, current MPNs from the
schematic netlist (`kicad-cli sch export netlist`). Prints every reference that was
added, removed, or changed value / footprint / MPN / position / rotation / side.
"""
import csv
import io
import pathlib
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile

BOARD_DIR = pathlib.Path(__file__).resolve().parents[2]
ZIP = BOARD_DIR / "main-board.kicad_pcb.zip"
PCB = BOARD_DIR / "main-board.kicad_pcb"
SCH = BOARD_DIR / "main-board.kicad_sch"
KICAD_CLI = shutil.which("kicad-cli") or r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
POS_TOL_MM = 0.005


def zip_csv(name):
    text = zipfile.ZipFile(ZIP).read(name).decode("utf-8-sig")
    return list(csv.DictReader(io.StringIO(text)))


def old_parts():
    parts = {r["designator"]: {"value": r["value"], "fp": r["footprint"], "mpn": r["mpn"],
                               "x": float(r["pos_x"]), "y": float(r["pos_y"]),
                               "rot": float(r["rotation"]) % 360, "side": r["side"]}
             for r in zip_csv("PCBWay_positions.csv")}
    for r in zip_csv("PCBWay_bom.csv"):  # BOM-only lines (no placement) still count
        for ref in (s.strip() for s in r["Designator"].split(",")):
            parts.setdefault(ref, {"value": r["Value"], "fp": r["Footprint"], "mpn": r["MPN"],
                                   "x": None, "y": None, "rot": None, "side": None})
    return parts


def new_parts():
    with tempfile.TemporaryDirectory() as d:
        pos, net = pathlib.Path(d) / "pos.csv", pathlib.Path(d) / "net.xml"
        subprocess.run([KICAD_CLI, "pcb", "export", "pos", "--format", "csv", "--units", "mm",
                        "--side", "both", "-o", str(pos), str(PCB)], check=True, capture_output=True)
        subprocess.run([KICAD_CLI, "sch", "export", "netlist", "--format", "kicadxml",
                        "-o", str(net), str(SCH)], check=True, capture_output=True)
        rows = list(csv.DictReader(io.StringIO(pos.read_text(encoding="utf-8-sig"))))
        comps = ET.parse(net).getroot().iter("comp")
        mpn = {c.get("ref"): next((f.text or "" for f in c.iter("field")
                                   if f.get("name") == "Manufacturer_Part_Number"), "") for c in comps}
    return {r["Ref"]: {"value": r["Val"], "fp": r["Package"], "mpn": mpn.get(r["Ref"], ""),
                       "x": float(r["PosX"]), "y": float(r["PosY"]),
                       "rot": float(r["Rot"]) % 360, "side": r["Side"]} for r in rows}


def main():
    old, new = old_parts(), new_parts()
    lines = []
    for ref in sorted(set(old) | set(new), key=lambda s: (s.rstrip("0123456789"), int("0" + s[len(s.rstrip("0123456789")):]))):
        o, n = old.get(ref), new.get(ref)
        if o is None:
            lines.append(f"ADDED    {ref:5s} {n['value']} | {n['fp']} | MPN {n['mpn']} | "
                         f"({n['x']:.3f}, {n['y']:.3f}) rot {n['rot']:g} {n['side']}")
            continue
        if n is None:
            lines.append(f"REMOVED  {ref:5s} {o['value']} | {o['fp']} | MPN {o['mpn']}")
            continue
        diffs = [f"{k}: {o[k]!r} -> {n[k]!r}" for k in ("value", "fp", "mpn", "side") if o[k] != n[k]]
        if o["x"] is not None and (abs(o["x"] - n["x"]) > POS_TOL_MM or abs(o["y"] - n["y"]) > POS_TOL_MM):
            diffs.append(f"position ({o['x']:.3f}, {o['y']:.3f}) -> ({n['x']:.3f}, {n['y']:.3f})")
        if o["rot"] is not None and abs(o["rot"] - n["rot"]) > 0.01:
            diffs.append(f"rotation {o['rot']:g} -> {n['rot']:g}")
        if diffs:
            lines.append(f"CHANGED  {ref:5s} " + "; ".join(diffs))
    print(f"PCBWay package: {len(old)} refs; current board: {len(new)} refs")
    print("\n".join(lines) if lines else "no assembly differences")
    return 0


if __name__ == "__main__":
    sys.exit(main())
