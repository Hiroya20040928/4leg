from __future__ import annotations

from pathlib import Path
from typing import Mapping

from a1_boundary.io import write_csv, write_jsonl


class ExperimentLogger:
    def __init__(self, output_dir: str | Path):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.records: list[dict] = []

    def append(self, record: Mapping[str, object]) -> None:
        self.records.append(dict(record))

    def flush(self) -> None:
        write_jsonl(self.output_dir / "trials.jsonl", self.records)
        write_csv(self.output_dir / "trials.csv", self.records)

