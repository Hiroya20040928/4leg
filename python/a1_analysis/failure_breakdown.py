from __future__ import annotations

from collections import Counter
from typing import Iterable, List


def failure_breakdown(records: Iterable[dict]) -> List[dict]:
    counter = Counter()
    for r in records:
        if str(r.get("trial_status")) != "recovered":
            counter[(str(r.get("controller_type", "unknown")), str(r.get("failure_reason", "unknown")))] += 1
    return [
        {"controller_type": controller, "failure_reason": reason, "count": count}
        for (controller, reason), count in sorted(counter.items())
    ]

