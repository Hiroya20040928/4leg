from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from statistics import mean
from typing import Iterable

from .plot_utils import configure_matplotlib, save_and_maybe_show


def plot_yaw_drift(records: Iterable[dict], output_dir: str | Path) -> Path:
    plt = configure_matplotlib()
    grouped = defaultdict(list)
    for r in records:
        grouped[str(r.get("controller_type", "unknown"))].append(float(r.get("yaw_drift_max", 0.0)))
    controllers = sorted(grouped)
    values = [mean(grouped[c]) if grouped[c] else 0.0 for c in controllers]
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.bar(controllers, values)
    ax.set_ylabel("Mean yaw drift [rad]")
    ax.set_title("Yaw drift by controller")
    ax.tick_params(axis="x", rotation=20)
    out = Path(output_dir) / "figures" / "yaw_drift.png"
    save_and_maybe_show(fig, out)
    return out

