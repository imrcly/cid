"""DigiKey keyword search for the pad-charger parts: py -3 dk_search.py "<keywords>" [limit]."""
import json
import os
import sys
import urllib.request

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
from provider_digikey import get_oauth_token  # noqa: E402

token, client_id = get_oauth_token()
body = {"Keywords": sys.argv[1], "Limit": int(sys.argv[2]) if len(sys.argv) > 2 else 20,
        "FilterOptionsRequest": {"SearchOptions": ["InStock", "HasDatasheet"],
                                 "MarketPlaceFilter": "ExcludeMarketPlace"}}
req = urllib.request.Request("https://api.digikey.com/products/v4/search/keyword",
                             data=json.dumps(body).encode(), method="POST",
                             headers={"Content-Type": "application/json", "X-DIGIKEY-Client-Id": client_id,
                                      "Authorization": "Bearer " + token})
for p in json.load(urllib.request.urlopen(req))["Products"]:
    params = {q["ParameterText"]: q["ValueText"] for q in p.get("Parameters", [])}
    print(p["ManufacturerProductNumber"], "|", p["Manufacturer"]["Name"], "|", p["Description"]["ProductDescription"],
          "| $%.2f | stock %d" % (p["UnitPrice"], p.get("QuantityAvailable", 0)))
    print("   ", "; ".join("%s=%s" % kv for kv in params.items() if kv[1] not in ("-", "")))
    print("   ", p.get("DatasheetUrl"))
