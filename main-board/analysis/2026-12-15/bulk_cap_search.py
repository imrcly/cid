"""Every in-stock 22 uF (and 10 uF, 16 V and up) 0603 ceramic at DigiKey. Writes bulk_cap_search.csv."""
import csv
import json
import pathlib
import urllib.request

from bulk_cap_stock import load

QUERIES = ('22uF 10V X5R 0603', '22uF 6.3V X5R 0603', '22uF 10V X6S 0603', '22uF 16V X5R 0603', '22uF 0603 ceramic capacitor',
           '10uF 25V X5R 0603', '10uF 16V X5R 0603', '10uF 10V X7R 0603')


def search(words, token, cid):
    body = {'Keywords': words, 'Limit': 50, 'FilterOptionsRequest': {'MinimumQuantityAvailable': 500, 'SearchOptions': ['InStock']}}
    req = urllib.request.Request('https://api.digikey.com/products/v4/search/keyword', data=json.dumps(body).encode(), headers={
        'Content-Type': 'application/json', 'Authorization': 'Bearer ' + token, 'X-DIGIKEY-Client-Id': cid,
        'X-DIGIKEY-Locale-Site': 'US', 'X-DIGIKEY-Locale-Currency': 'USD'})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def main():
    token, cid = load('digikey').get_oauth_token()
    found = {}
    for q in QUERIES:
        data = search(q, token, cid)
        for p in data.get('Products', []):
            v = {x['ParameterText']: x['ValueText'] for x in p.get('Parameters', [])}
            size, cap = v.get('Package / Case', ''), v.get('Capacitance', '')
            if '0603' not in size or cap not in ('22 µF', '10 µF'):
                continue
            found[p['ManufacturerProductNumber']] = [
                p['Manufacturer']['Name'], p['ManufacturerProductNumber'], cap, v.get('Tolerance', ''), v.get('Voltage - Rated', ''),
                v.get('Temperature Coefficient', ''), v.get('Thickness (Max)', ''), p.get('QuantityAvailable', 0),
                p['ProductStatus']['Status'], p.get('UnitPrice', ''), v.get('Features', ''), p.get('ProductUrl', '')]
    rows = sorted(found.values(), key=lambda r: (r[2], r[4], -r[7]))
    with pathlib.Path(__file__).with_suffix('.csv').open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow('maker mpn capacitance tolerance rated_v dielectric thickness_max digikey_stock status price features url'.split())
        w.writerows(rows)
    for r in rows:
        if r[7] >= 1000 and r[8] == 'Active':
            print(*r[:10], sep=' | ')


if __name__ == '__main__':
    main()
