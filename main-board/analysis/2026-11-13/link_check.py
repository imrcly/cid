"""Report wikilinks in vault notes that resolve to no note file (by basename, anywhere in the vault).

usage: py -3 link_check.py "<vault>" NOTE.md [NOTE.md ...]
"""
import re
import sys
from pathlib import Path

vault = Path(sys.argv[1])
names = {p.stem for p in vault.rglob("*.md") if ".trash" not in p.parts}
for note in sys.argv[2:]:
    text = Path(note).read_text(encoding="utf-8")
    links = {m.split("|")[0].split("#")[0].strip() for m in re.findall(r"\[\[([^\]]+)\]\]", text)}
    missing = sorted(l for l in links if l not in names)
    print(f"{Path(note).name}: {len(links)} links, missing: {missing or 'none'}")
