"""Cross-check DigiKey stock via KeywordSearch (a second endpoint) for the given MPNs.

usage: py -3 dk_keyword.py <mpn> [...]
Prints each exact-MPN hit's DigiKey PN variations, package type and quantity.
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
for mpn in sys.argv[1:]:
    body = json.dumps({"Keywords": mpn, "Limit": 10, "Offset": 0}).encode()
    req = urllib.request.Request("https://api.digikey.com/products/v4/search/keyword", data=body, headers=hdr)
    with urllib.request.urlopen(req, timeout=30) as r:
        res = json.load(r)
    hits = [p for p in res.get("Products", []) + res.get("ExactMatches", []) if p.get("ManufacturerProductNumber") == mpn]
    print(f"=== {mpn}: {len(hits)} exact hit(s)")
    seen = set()
    for p in hits:
        for v in p.get("ProductVariations", []):
            k = v.get("DigiKeyProductNumber")
            if k in seen:
                continue
            seen.add(k)
            print(f"    {k:28} {v.get('PackageType', {}).get('Name', ''):18} qty {v.get('QuantityAvailableforPackageType')}"
                  f"  mkt {v.get('MarketPlace')}  status {p.get('ProductStatus', {}).get('Status')}  total {p.get('QuantityAvailable')}")
