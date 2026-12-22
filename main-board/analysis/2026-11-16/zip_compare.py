"""Compare two fab zips file by file, ignoring Gerber/Excellon header lines that only carry the export date
(%TF.CreationDate, G04 Created by / date comments, ; DRILL file ... date).

usage: py -3 zip_compare.py A.zip B.zip
"""
import re
import sys
import zipfile

DATE_LINE = re.compile(r"^(%TF\.CreationDate|G04 Created by|G04 .*Date|; DRILL file|; FORMAT|;.*Date)")


def body(z, name):
    lines = z.read(name).decode("ascii", errors="replace").splitlines()
    return [l for l in lines if not DATE_LINE.match(l)]


with zipfile.ZipFile(sys.argv[1]) as a, zipfile.ZipFile(sys.argv[2]) as b:
    na, nb = set(a.namelist()), set(b.namelist())
    for n in sorted(na | nb):
        if n not in na or n not in nb:
            print(f"only in {'B' if n in nb else 'A'}: {n}")
            continue
        la, lb = body(a, n), body(b, n)
        diff = sum(x != y for x, y in zip(la, lb)) + abs(len(la) - len(lb))
        print(f"{'same' if not diff else f'{diff} lines differ'}: {n}")
