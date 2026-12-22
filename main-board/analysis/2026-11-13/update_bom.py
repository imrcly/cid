"""Refresh a curated bom.csv from the schematic netlist and a DigiKey stock sweep, keeping its format.

For every row: MPN, Manufacturer, DigiKey, Mouser and Datasheet come from the netlist fields of the
row's references (all references in a row must agree), DK_Stock from the sweep TSV, Validated = DATE.
--add REFS adds a row for references the CSV lacks (e.g. a part changing from DNP to fitted).
--set REF:COLUMN=VALUE overrides one cell of the row holding REF.

usage: py -3 update_bom.py bom.csv netlist.xml stock.tsv DATE [--add R2,R3] [--set J5:MO_Stock=31746 ...]
"""
import csv
import sys
import xml.etree.ElementTree as ET

bom_path, xml_path, tsv_path, date = sys.argv[1:5]
adds, sets = [], []
rest = sys.argv[5:]
while rest:
    flag, val, rest = rest[0], rest[1], rest[2:]
    (adds if flag == "--add" else sets).append(val)

comps = {}
for c in ET.parse(xml_path).getroot().iter("comp"):
    f = {x.get("name"): (x.text or "") for x in c.iter("field")}
    comps[c.get("ref")] = dict(value=c.findtext("value", ""), fp=c.findtext("footprint", "").split(":")[-1], **f)
with open(tsv_path, encoding="utf-8") as f:
    stock = {r["dk_pn"]: r["qty_this_pn"] for r in csv.DictReader(f, delimiter="\t")}

with open(bom_path, encoding="utf-8", newline="") as f:
    reader = csv.DictReader(f)
    cols, rows = reader.fieldnames, list(reader)
for refs in adds:
    first = comps[refs.split(",")[0]]
    rows.append({c: "" for c in cols} | {"Reference": refs, "Qty": str(len(refs.split(","))),
                                          "Value": first["value"], "Footprint": first["fp"]})

for row in rows:
    refs = row["Reference"].split(",")
    fields = [comps[r] for r in refs]
    key = lambda c: (c.get("Manufacturer_Part_Number"), c.get("DigiKey"), c.get("Manufacturer_Name"))
    assert len({key(c) for c in fields}) == 1, f"{row['Reference']}: symbols disagree"
    c = fields[0]
    row["MPN"], row["Manufacturer"], row["DigiKey"] = key(c)[0], key(c)[2], key(c)[1]
    row["Mouser"] = c.get("Mouser Part Number", row["Mouser"])
    row["Datasheet"] = c.get("Datasheet", "").replace("${KIPRJMOD}/../", "")
    row["DK_Stock"] = stock.get(row["DigiKey"], row["DK_Stock"] if not row["DigiKey"] else "")
    row["Chosen_Distributor"] = row["Chosen_Distributor"] or "DigiKey"
    row["Validated"] = date
for s in sets:
    ref, kv = s.split(":", 1)
    col, val = kv.split("=", 1)
    next(r for r in rows if ref in r["Reference"].split(","))[col] = val

with open(bom_path, "w", encoding="utf-8", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols, lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
print(f"{len(rows)} rows written")
