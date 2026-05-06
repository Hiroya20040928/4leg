from __future__ import annotations

from collections import defaultdict
from typing import Iterable, List

from a1_boundary.surrogate import LogisticBoundarySurrogate


def fit_by_controller(records: Iterable[dict]) -> dict[str, LogisticBoundarySurrogate]:
    grouped: dict[str, list[dict]] = defaultdict(list)
    for r in records:
        grouped[str(r.get("controller_type", "unknown"))].append(r)
    return {controller: LogisticBoundarySurrogate.from_records(rows) for controller, rows in grouped.items()}


def estimate_threshold_table(records: Iterable[dict]) -> List[dict]:
    models = fit_by_controller(records)
    rows: List[dict] = []
    for controller, model in models.items():
        for sigma in [0.0, 0.25, 0.5, 0.75]:
            rows.append(
                {
                    "controller_type": controller,
                    "phase": sigma,
                    "J50_estimate": model.j50(sigma),
                    "J95_estimate": model.j95(sigma),
                    "model_fitted": model.fitted,
                    "fit_warning": model.metadata.get("fit_warning", ""),
                }
            )
    return rows

