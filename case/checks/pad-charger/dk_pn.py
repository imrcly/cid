"""DigiKey part numbers, price and stock for exact MPNs: py -3 dk_pn.py MPN[@search words] ..."""
import json
import os
import sys
import urllib.request

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
from provider_digikey import get_oauth_token  # noqa: E402

token, client_id = get_oauth_token()
for arg in sys.argv[1:]:
    mpn, _, words = arg.partition("@")
    body = {"Keywords": words or mpn, "Limit": 10, "FilterOptionsRequest": {"MarketPlaceFilter": "ExcludeMarketPlace"}}
    req = urllib.request.Request("https://api.digikey.com/products/v4/search/keyword", data=json.dumps(body).encode(),
                                 method="POST", headers={"Content-Type": "application/json", "X-DIGIKEY-Client-Id": client_id,
                                                         "Authorization": "Bearer " + token})
    for p in json.load(urllib.request.urlopen(req))["Products"]:
        if p["ManufacturerProductNumber"] != mpn:
            continue
        pns = [v["DigiKeyProductNumber"] for v in p.get("ProductVariations", [])]
        print(mpn, "|", p["Manufacturer"]["Name"], "|", p["Description"]["ProductDescription"], "|", ", ".join(pns),
              "| $%.2f | stock %d |" % (p["UnitPrice"], p.get("QuantityAvailable", 0)), p.get("ProductUrl"))
