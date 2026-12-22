#!/usr/bin/env python3
"""
Compare two PCBWay fab zips file by file, ignoring the lines that carry only a
creation date or tool stamp (gerber %TF.CreationDate / G04 Created by, Excellon
and IPC-356 date headers).

    py -3 main-board/analysis/bom-delta-2026-11-23/fab_zip_diff.py A.zip B.zip

Prints per file: same, differs (lines only in A / only in B), or only in one zip.
"""
import difflib
import re
import sys
import zipfile

STAMP = re.compile(r"CreationDate|Created by|^; DRILL file .* date|^;.*\d{4}-\d{2}-\d{2}|^P  JOB|^C  .*\d{4}|"
                   r"GenerationSoftware|^%TF\.ProjectId|^;#@! TF\.ProjectId")


def lines(z, name):
    text = z.read(name).decode("utf-8-sig", "replace").replace("\r\n", "\n")
    return [l for l in text.split("\n") if not STAMP.search(l)]


def main():
    a, b = zipfile.ZipFile(sys.argv[1]), zipfile.ZipFile(sys.argv[2])
    names = sorted(set(a.namelist()) | set(b.namelist()))
    for n in names:
        if n not in a.namelist() or n not in b.namelist():
            print(f"{n:32s} only in {'B' if n in b.namelist() else 'A'}")
            continue
        la, lb = lines(a, n), lines(b, n)
        if la == lb:
            print(f"{n:32s} same")
            continue
        d = [l for l in difflib.unified_diff(la, lb, lineterm="", n=0) if l[:1] in "+-" and l[:3] not in ("+++", "---")]
        print(f"{n:32s} differs: {sum(l[0] == '-' for l in d)} lines only in A, {sum(l[0] == '+' for l in d)} only in B")
        for l in d[:6]:
            print("    " + l[:150])


if __name__ == "__main__":
    main()
