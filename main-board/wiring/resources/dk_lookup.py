"""DigiKey part numbers for the harness ymls: prints each MPN's DigiKey PNs, maker and stock.
    py -3 dk_lookup.py MPN [MPN ...]
"""
import os
import sys

sys.path.insert(0, os.path.expanduser("~/.claude/skills/digikey/scripts"))
import provider_digikey as dk  # noqa: E402

for mpn in sys.argv[1:]:
    p = dk.search_digikey(mpn)
    if not p:
        print(mpn, "-> not found")
        continue
    print(mpn, "->", p.get("ManufacturerProductNumber"), "|", (p.get("Manufacturer") or {}).get("Name"), "|",
          dk._digikey_pns(p), "| stock", p.get("QuantityAvailable"))
