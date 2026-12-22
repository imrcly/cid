"""DigiKey ProductDetails sweep for every DigiKey PN in a kicad-cli XML netlist.

usage: py -3 stock_sweep.py main-board.xml > stock.tsv
Prints: DK PN, schematic MPN, DigiKey MPN, match, status, qty for the variation matching the DK PN,
total qty, marketplace flag, lead weeks, refs. DNP symbols are skipped.
"""
import json
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
from provider_digikey import _get_digikey_token  # noqa: E402

lines = {}
for c in ET.parse(sys.argv[1]).getroot().iter("comp"):
    if any(p.get("name") in ("dnp", "exclude_from_bom") for p in c.iter("property")):
        continue
    f = {x.get("name"): (x.text or "") for x in c.iter("field")}
    dk = f.get("DigiKey", "")
    if dk:
        lines.setdefault((dk, f.get("Manufacturer_Part_Number", "")), []).append(c.get("ref"))

token = _get_digikey_token()
assert token, "no DigiKey token"
hdr = {"X-DIGIKEY-Client-Id": os.environ["DIGIKEY_CLIENT_ID"], "Authorization": f"Bearer {token}",
       "X-DIGIKEY-Locale-Site": "US", "X-DIGIKEY-Locale-Currency": "USD", "Accept": "application/json"}

print("dk_pn\tsch_mpn\tdk_mpn\tmatch\tstatus\tqty_this_pn\tqty_total\tmarketplace\tlead_wk\trefs")
for (dk, mpn), refs in sorted(lines.items()):
    url = f"https://api.digikey.com/products/v4/search/{urllib.parse.quote(dk, safe='')}/productdetails"
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers=hdr), timeout=30) as r:
            p = json.load(r)["Product"]
    except urllib.error.HTTPError as e:
        print(f"{dk}\t{mpn}\tHTTP {e.code}\t\t\t\t\t\t\t{','.join(refs)}")
        continue
    var = next((v for v in p.get("ProductVariations", []) if v.get("DigiKeyProductNumber") == dk), {})
    dk_mpn = p.get("ManufacturerProductNumber", "")
    print("\t".join(str(x) for x in (
        dk, mpn, dk_mpn, "OK" if dk_mpn == mpn else "MISMATCH",
        p.get("ProductStatus", {}).get("Status", ""), var.get("QuantityAvailableforPackageType", "?"),
        p.get("QuantityAvailable", ""), var.get("MarketPlace", ""), p.get("ManufacturerLeadWeeks", ""),
        ",".join(refs))))
