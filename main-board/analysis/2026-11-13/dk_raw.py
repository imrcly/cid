"""Print the stock-related fields of DigiKey ProductDetails for the given DigiKey PNs (debug the sweep).

usage: py -3 dk_raw.py <dk_pn> [...]
"""
import json
import os
import sys
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
from provider_digikey import _get_digikey_token  # noqa: E402

token = _get_digikey_token()
hdr = {"X-DIGIKEY-Client-Id": os.environ["DIGIKEY_CLIENT_ID"], "Authorization": f"Bearer {token}",
       "X-DIGIKEY-Locale-Site": "US", "X-DIGIKEY-Locale-Currency": "USD", "Accept": "application/json"}
for dk in sys.argv[1:]:
    url = f"https://api.digikey.com/products/v4/search/{urllib.parse.quote(dk, safe='')}/productdetails"
    with urllib.request.urlopen(urllib.request.Request(url, headers=hdr), timeout=30) as r:
        p = json.load(r)["Product"]
    print("===", dk, p.get("ManufacturerProductNumber"), "|", p.get("Description", {}).get("DetailedDescription"))
    print({k: p.get(k) for k in ("QuantityAvailable", "ManufacturerPublicQuantity", "NormallyStocking",
                                 "Discontinued", "EndOfLife", "BackOrderNotAllowed", "ProductUrl")})
    for v in p.get("ProductVariations", []):
        print("   ", v.get("DigiKeyProductNumber"), v.get("PackageType", {}).get("Name"),
              "qty", v.get("QuantityAvailableforPackageType"), "mkt", v.get("MarketPlace"),
              "min", v.get("MinimumOrderQuantity"))
