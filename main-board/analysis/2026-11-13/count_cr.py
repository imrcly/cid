"""Count CR bytes in each staged blob (git index), to confirm files are stored LF.

usage: py -3 count_cr.py REPO PATH [PATH ...]
"""
import subprocess
import sys

repo = sys.argv[1]
for path in sys.argv[2:]:
    blob = subprocess.run(["git", "-C", repo, "cat-file", "blob", f":{path}"], capture_output=True, check=True).stdout
    print(f"{path}: {blob.count(b'\r')} CR, {blob.count(b'\n')} LF")
