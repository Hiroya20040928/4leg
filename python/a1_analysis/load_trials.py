from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Iterable, List


def load_trials(path: str | Path) -> List[dict]:
    p = Path(path)
    if not p.exists():
        return []
    if p.suffix == ".jsonl":
        return [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]
    with p.open("r", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def write_table(path: str | Path, rows: Iterable[dict]) -> None:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = [dict(r) for r in rows]
    if not rows:
        out.write_text("", encoding="utf-8")
        return
    fields = sorted({k for row in rows for k in row.keys()})
    with out.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

