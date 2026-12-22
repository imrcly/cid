"""Convert CRLF line endings to LF in place (CID repo stores every text file LF; Konnect and KiCad write CRLF on yt).

usage: py -3 lf_normalize.py FILE [FILE ...]
"""
import sys

for path in sys.argv[1:]:
    with open(path, "rb") as f:
        data = f.read()
    fixed = data.replace(b"\r\n", b"\n")
    if fixed != data:
        with open(path, "wb") as f:
            f.write(fixed)
    print(f"{path}: {data.count(b'\r\n')} CRLF -> LF, {fixed.count(b'\r')} CR left")
