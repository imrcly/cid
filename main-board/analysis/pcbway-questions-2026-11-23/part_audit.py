"""Cross-check every fitted BOM part of the main board: schematic fields, footprint, DigiKey's own
record for the DigiKey part number, and bom/bom.csv.

  py -3 part_audit.py NETLIST.xml [--refresh]
NETLIST.xml: kicad-cli sch export netlist --format kicadxml. DigiKey records are cached in dk/<PN>.json
next to this script (--refresh fetches them again). Prints one block per BOM line with every
disagreement marked '!!', then a count.
"""
import csv
import json
import os
import pathlib
import re
import sys
import unicodedata
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

HERE = pathlib.Path(__file__).resolve().parent
BOARD = HERE.parents[1]
CACHE = HERE / "dk"
PACKAGE = re.compile(r"(V?QFN|DFN|W?SON|SOT|SOIC|SOP|TSSOP|MSOP|LGA|BGA|TSOT|SOD|SMA|SMB|SMC)-?\d", re.I)


def dk_record(pn, refresh):
    path = CACHE / (re.sub(r"[^A-Za-z0-9._-]", "_", pn) + ".json")
    if path.exists() and not refresh:
        return json.loads(path.read_text(encoding="utf-8"))
    sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
    from provider_digikey import _get_digikey_token  # noqa: E402
    hdr = {"X-DIGIKEY-Client-Id": os.environ["DIGIKEY_CLIENT_ID"], "Authorization": "Bearer " + _get_digikey_token(),
           "X-DIGIKEY-Locale-Site": "US", "X-DIGIKEY-Locale-Currency": "USD", "Accept": "application/json"}
    url = "https://api.digikey.com/products/v4/search/%s/productdetails" % urllib.parse.quote(pn, safe="")
    with urllib.request.urlopen(urllib.request.Request(url, headers=hdr), timeout=30) as r:
        rec = json.load(r)
    CACHE.mkdir(exist_ok=True)
    path.write_text(json.dumps(rec, indent=1), encoding="utf-8")
    return rec


def params(prod):
    return {p.get("ParameterText"): p.get("ValueText") for p in prod.get("Parameters", [])}


def norm(s):
    s = unicodedata.normalize("NFKD", s or "").encode("ascii", "ignore").decode()
    return re.sub(r"[^A-Z0-9]", "", s.upper())


def same_mpn(ours, dk):
    """Equal, or ours is DigiKey's plus a plating/packaging suffix in brackets: SM05B-SRSS-TB(LF)(SN)."""
    return norm(ours) == norm(dk) or (ours.startswith(dk) and re.fullmatch(r"(\([A-Z0-9]+\))+", ours[len(dk):]))


def same_maker(ours, dk):
    """First words agree, also against a former name: 'JST' ~ 'JST Sales America Inc.',
    'CUI Devices' ~ 'Same Sky (Formerly CUI Devices)', 'Wurth' ~ 'Würth'."""
    first = lambda s: norm((s or "").split()[0]) if (s or "").split() else ""
    return first(ours) in {first(n) for n in [dk] + re.findall(r"Formerly ([^)]+)", dk)}


def value_number(text):
    """'2.2k' / '10uF' / '27' / '4.7 µF' / '100 kOhms' -> float in base units, or None."""
    m = re.match(r"\s*([0-9.]+)\s*([pnuµmkKM]?)", (text or "").replace("R", "."))
    if not m:
        return None
    scale = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "µ": 1e-6, "m": 1e-3, "k": 1e3, "K": 1e3, "M": 1e6, "": 1}[m[2]]
    return float(m[1].rstrip(".")) * scale


def main():
    refresh = "--refresh" in sys.argv
    comps = {}
    for c in ET.parse(sys.argv[1]).getroot().iter("comp"):
        props = {p.get("name") for p in c.iter("property")}
        if "exclude_from_bom" in props or "dnp" in props:
            continue
        f = {fl.get("name"): (fl.text or "").strip() for fl in c.iter("field")}
        comps[c.get("ref")] = dict(f, Value=c.findtext("value") or "", Footprint=c.findtext("footprint") or "",
                                   Datasheet=c.findtext("datasheet") or "",
                                   lib=f"{c.find('libsource').get('lib')}:{c.find('libsource').get('part')}")
    bom = {}
    with open(BOARD / "bom" / "bom.csv", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            for ref in row["Reference"].split(","):
                bom[ref.strip()] = row

    groups = {}
    for ref, f in comps.items():
        key = (f.get("Manufacturer_Part_Number", ""), f["Footprint"], f["Value"])
        groups.setdefault(key, []).append(ref)
    problems = 0
    for (mpn, fp, value), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
        f = comps[refs[0]]
        notes = []
        dkpn = f.get("DigiKey", "")
        rec = dk_record(dkpn, refresh) if dkpn else None
        prod = (rec or {}).get("Product", {})
        if not dkpn:
            notes.append("!! no DigiKey part number")
        elif not prod:
            notes.append(f"!! DigiKey has no record for {dkpn}")
        else:
            p = params(prod)
            dk_mpn = prod.get("ManufacturerProductNumber", "")
            dk_mfr = prod.get("Manufacturer", {}).get("Name", "")
            if not same_mpn(mpn, dk_mpn):
                notes.append(f"!! MPN {mpn!r} but DigiKey {dkpn} is {dk_mpn!r}")
            mfr = f.get("Manufacturer_Name", "")
            if not same_maker(mfr, dk_mfr):
                notes.append(f"!! Manufacturer_Name {mfr!r} but DigiKey maker {dk_mfr!r}")
            other = f.get("Manufacturer", "")
            if other and not same_maker(other, dk_mfr):
                notes.append(f"!! Manufacturer field {other!r} but DigiKey maker {dk_mfr!r}")
            pkg = " / ".join(x for x in (p.get("Package / Case"), p.get("Supplier Device Package")) if x)
            notes.append(f"   DigiKey: {dk_mpn} | {dk_mfr} | {pkg} | {prod.get('ProductStatus', {}).get('Status', '')} | stock {prod.get('QuantityAvailable')}")
            size = re.search(r"\b(0201|0402|0603|0805|1206)\b", fp)
            if size and size[1] not in (p.get("Package / Case") or ""):
                notes.append(f"!! footprint {fp} but DigiKey package {p.get('Package / Case')!r}")
            for key in ("Resistance", "Capacitance"):
                if key in p and value_number(value) is not None and value_number(p[key]) is not None:
                    a, b = value_number(value), value_number(p[key])
                    if abs(a - b) > 1e-3 * b:
                        notes.append(f"!! value {value!r} but DigiKey {key} {p[key]!r}")
        # a footprint or datasheet name that spells out a different part number (package names, KiCad's
        # "1005Metric" and "1x04-1MP" tokens, and a maker's series or catalog sheet are not part numbers)
        maker = norm((f.get("Manufacturer_Name") or "?").split()[0])
        for label, text in (("footprint", fp.split(":")[-1]), ("datasheet", os.path.basename(f["Datasheet"]))):
            for t in re.split(r"[^A-Za-z0-9-]+", text):
                if len(t) < 8 or not re.search(r"\d", t) or not re.search(r"[A-Za-z]{2}", t):
                    continue
                if PACKAGE.match(t) or "Metric" in t or re.match(r"\d+x\d+", t):
                    continue
                if re.search(r"series|catalog", t, re.I) or norm(t.split("-")[0]) == maker:
                    continue
                if norm(t) not in norm(mpn) and norm(mpn) not in norm(t):
                    notes.append(f"!! {label} names {t!r}, part is {mpn!r}")
                elif label == "footprint" and not fp.startswith(("Connector_", "RF_Module:")):
                    notes.append(f"!! footprint is named after the part ({t!r}), not its package")
        ds = f["Datasheet"].replace("${KIPRJMOD}", str(BOARD))
        if ds and not ds.startswith("http") and not pathlib.Path(ds).exists():
            notes.append(f"!! datasheet file missing: {f['Datasheet']}")
        for ref in refs:
            row = bom.get(ref)
            if row is None:
                notes.append(f"!! {ref} not in bom.csv")
                continue
            for col, want in (("MPN", mpn), ("DigiKey", dkpn), ("Value", value), ("Footprint", fp.split(':')[-1])):
                if norm(row[col]) != norm(want):
                    notes.append(f"!! bom.csv {ref} {col} {row[col]!r}, schematic {want!r}")
        flagged = [n for n in notes if n.startswith("!!")]
        problems += len(flagged)
        print(f"{', '.join(sorted(refs))}: {value} | {mpn} | {fp} | lib {f['lib']}")
        for n in notes:
            print("  " + n)
    extra = sorted(set(bom) - set(comps))
    if extra:
        print("!! in bom.csv but not a fitted schematic part:", ", ".join(extra))
        problems += len(extra)
    print(f"\n{problems} disagreement(s) across {len(comps)} parts in {len(groups)} BOM lines")


if __name__ == "__main__":
    main()
