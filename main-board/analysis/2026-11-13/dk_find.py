"""DigiKey KeywordSearch by description, listing in-stock cut-tape hits.

usage: py -3 dk_find.py "<keywords>" [must-contain-in-description ...]
Prints MPN, maker, CT DigiKey PN and qty, description for hits with CT stock > 0.
"""
import json
import os
import sys
import urllib.request

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
from provider_digikey import _get_digikey_token  # noqa: E402

token = _get_digikey_token()
hdr = {"X-DIGIKEY-Client-Id": os.environ["DIGIKEY_CLIENT_ID"], "Authorization": f"Bearer {token}",
       "X-DIGIKEY-Locale-Site": "US", "X-DIGIKEY-Locale-Currency": "USD",
       "Content-Type": "application/json", "Accept": "application/json"}
kw, must = sys.argv[1], [m.upper() for m in sys.argv[2:]]
body = json.dumps({"Keywords": kw, "Limit": 50, "Offset": 0,
                   "SortOptions": {"Field": "QuantityAvailable", "SortOrder": "Descending"}}).encode()
req = urllib.request.Request("https://api.digikey.com/products/v4/search/keyword", data=body, headers=hdr)
with urllib.request.urlopen(req, timeout=30) as r:
    res = json.load(r)
for p in res.get("Products", []):
    desc = p.get("Description", {}).get("DetailedDescription", "") or p.get("Description", {}).get("ProductDescription", "")
    if any(m not in desc.upper() for m in must):
        continue
    for v in p.get("ProductVariations", []):
        if "Cut Tape" in v.get("PackageType", {}).get("Name", "") and (v.get("QuantityAvailableforPackageType") or 0) > 0:
            print(f"{p.get('ManufacturerProductNumber'):26} {p.get('Manufacturer', {}).get('Name', '')[:22]:22} "
                  f"{v.get('DigiKeyProductNumber'):28} {v.get('QuantityAvailableforPackageType'):>9}  {desc}")
