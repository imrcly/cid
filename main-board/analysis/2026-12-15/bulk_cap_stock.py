"""DigiKey and Mouser stock for 0603 bulk-capacitor candidates (C11 C12 C15 C21 C29). Writes bulk_cap_stock.csv."""
import csv
import pathlib
import sys

KH = pathlib.Path('C:/Users/tmiller/Documents/Projects/kicad-happy/skills')
MPNS = '''CL10A106MP8NQWC C1608X5R1E106M080AC C1608X5R1C106M080AB C1608X5R1A106M080AC
C1608X5R1A226M080AC C1608X5R0J226M080AC GRM188R61E106MA73D GRM188R61C106MAALD
GRM188R61A226ME15D GRM188R60J226MEA0D CL10A226MP8NUNE CL10A226MO7JZNC CL10A226KQ8NRNE LMK107BBJ226MA-T'''.split()


def load(vendor):
    sys.path.insert(0, str(KH / vendor / 'scripts'))
    return __import__(f'provider_{vendor}')


def main():
    dk, mo = load('digikey'), load('mouser')
    token, cid = dk.get_oauth_token()
    key = mo._get_api_key()
    rows = []
    for mpn in MPNS:
        d = dk.search_digikey_with_token(mpn, token, cid) or {}
        m = mo.search_mouser(mpn, key) or {}
        rows.append((mpn, d, m))
    if '--keys' in sys.argv:
        print(sorted(rows[0][1]), sorted(rows[0][2]))
        return
    out = pathlib.Path(__file__).with_suffix('.csv')
    with out.open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['mpn', 'digikey_stock', 'digikey_status', 'digikey_price', 'digikey_pn', 'mouser_stock', 'mouser_pn'])
        for mpn, d, m in rows:
            st = d.get('ProductStatus')
            pn = next((v.get('DigiKeyProductNumber') for v in d.get('ProductVariations') or []
                       if 'Cut Tape' in str(v.get('PackageType'))), '')
            row = [mpn if d.get('ManufacturerProductNumber', mpn) == mpn else f"{mpn} -> {d['ManufacturerProductNumber']}",
                   d.get('QuantityAvailable', 0), st.get('Status') if isinstance(st, dict) else st, d.get('UnitPrice', ''), pn,
                   m.get('AvailabilityInStock', ''), m.get('MouserPartNumber', '')]
            w.writerow(row)
            print(*row, sep=' | ')


if __name__ == '__main__':
    main()
