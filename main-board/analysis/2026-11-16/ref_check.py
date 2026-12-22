"""Every file the CID project points at must exist and be tracked by git: KiCad 3D models and Datasheet
fields (${KIPRJMOD}-relative), library-table URIs, and import_step/import_stl paths in the build123d scripts.
Prints each reference that is missing or untracked, and the totals.

usage: py -3 ref_check.py REPO
"""
import re
import subprocess
import sys
from pathlib import Path

repo = Path(sys.argv[1]).resolve()
tracked = {(repo / p).resolve() for p in subprocess.run(["git", "-C", str(repo), "ls-files"], capture_output=True,
                                                         text=True, check=True).stdout.splitlines()}
refs = []  # (source file, referenced path)
for f in repo.rglob("*"):
    if not f.is_file() or ".git" in f.parts or "analysis" in f.parts or ".history" in f.parts:
        continue
    if f.suffix in (".kicad_pcb", ".kicad_sch", ".kicad_mod") or f.name in ("fp-lib-table", "sym-lib-table"):
        text = f.read_text(encoding="utf-8", errors="replace")
        prj = f.parent.parent if f.parent.suffix == ".pretty" else f.parent
        for raw in re.findall(r'\(model "([^"]+)"', text) + re.findall(r'\(uri "([^"]+)"\)', text) + \
                re.findall(r'\(property "Datasheet" "([^"~][^"]*)"', text):
            if "${KIPRJMOD}" in raw:
                refs.append((f, (prj / raw.replace("${KIPRJMOD}", ".").lstrip("/")).resolve()))
            elif raw.startswith("${") or raw.startswith("http"):
                continue  # stock KiCad library variables and web links are outside the repo by design
            else:
                refs.append((f, Path(raw) if Path(raw).is_absolute() else (prj / raw).resolve()))
    elif f.suffix == ".py":
        text = f.read_text(encoding="utf-8", errors="replace")
        for raw in re.findall(r'import_(?:step|stl)\(\s*["\']([^"\']+)["\']', text):
            p = Path(raw)
            # scripts run from the repo root (see their usage lines); try that, then the script's folder
            cand = [repo / p, f.parent / p] if not p.is_absolute() else [p]
            refs.append((f, next((c.resolve() for c in cand if c.exists()), cand[0].resolve())))

bad = 0
for src, p in sorted(set(refs), key=lambda r: str(r[1])):
    state = "missing" if not p.exists() else ("untracked" if p not in tracked else None)
    if state:
        bad += 1
        print(f"{state:9} {p}  <- {src.relative_to(repo)}")
print(f"{len(set(p for _, p in refs))} referenced files, {bad} missing or untracked")
