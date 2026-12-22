"""Final coverage check for the 2026-11-13 datasheet sweep:
- every PDF in reference/ (except the excluded duplicates and the non-datasheet) has <file>.pdf.md
- every note that links the part-notes index is listed in the index, and every index link resolves

usage: py -3 coverage_check.py REPO VAULT
"""
import re
import sys
from pathlib import Path

repo, vault = Path(sys.argv[1]), Path(sys.argv[2])
skip = lambda p: p.name.endswith("(1).pdf") or p.name.startswith("Tom Judd")
pdfs = [p for p in (repo / "reference").glob("*.pdf") if not skip(p)]
missing_md = [p.name for p in pdfs if not p.with_name(p.name + ".md").exists()]
print(f"reference PDFs: {len(pdfs)}, without MarkItDown text: {missing_md or 'none'}")

notes = {p.stem: p for p in vault.rglob("*.md") if ".trash" not in p.parts}
index = notes["Memory - CID main-board part notes index"].read_text(encoding="utf-8")
listed = {m.split("|")[0].strip() for m in re.findall(r"\[\[([^\]]+)\]\]", index)}
print(f"index links: {len(listed)}, unresolved: {sorted(l for l in listed if l not in notes and l.lower() != 'cid') or 'none'}")
pointing = [n for n, p in notes.items() if n != "Memory - CID main-board part notes index"
            and "[[Memory - CID main-board part notes index]]" in p.read_text(encoding="utf-8", errors="replace")]
print(f"notes linking the index: {len(pointing)}, not listed in it: {sorted(set(pointing) - listed) or 'none'}")
