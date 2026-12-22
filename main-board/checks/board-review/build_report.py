"""Rebuild REVIEW-<date>.md: judgement findings, report.py's merge, then lead.md under the title. Run from the repo root."""
import datetime
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).parent
subprocess.run([sys.executable, HERE / "judgement.py"], check=True)
subprocess.run([sys.executable, pathlib.Path.home() / ".claude/skills/board-review/scripts/report.py", "--out", HERE,
                "--title", "CID main board v1", "--previous", HERE / "none.csv"], check=True)
p = HERE / f"REVIEW-{datetime.date.today().isoformat()}.md"
title, rest = p.read_text(encoding="utf-8").split("\n", 1)
p.write_text(title + "\n" + (HERE / "lead.md").read_text(encoding="utf-8") + rest.lstrip("\n"), encoding="utf-8", newline="\n")
