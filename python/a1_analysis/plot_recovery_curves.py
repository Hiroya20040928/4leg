from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from typing import Iterable

from .plot_utils import configure_matplotlib, save_and_maybe_show


def plot_recovery_curves(records: Iterable[dict], output_dir: str | Path) -> Path:
    plt = configure_matplotlib()
    grouped = defaultdict(lambda: defaultdict(lambda: [0, 0]))
    for r in records:
        controller = str(r.get("controller_type", "unknown"))
        impulse = round(float(r.get("impulse_target", r.get("impulse_actual", 0.0))), 3)
        grouped[controller][impulse][1] += 1
        if str(r.get("trial_status")) == "recovered":
            grouped[controller][impulse][0] += 1
    fig, ax = plt.subplots(figsize=(7, 4))
    for controller, by_impulse in sorted(grouped.items()):
        xs = sorted(by_impulse)
        ys = [by_impulse[x][0] / max(by_impulse[x][1], 1) for x in xs]
        ax.plot(xs, ys, marker="o", label=controller)
    ax.set_xlabel("Lateral impulse Jy [N*s]")
    ax.set_ylabel("Recovery rate")
    ax.set_ylim(-0.05, 1.05)
    ax.set_title("Quick recovery curves (pipeline verification)")
    ax.legend()
    out = Path(output_dir) / "figures" / "recovery_curves.png"
    save_and_maybe_show(fig, out)
    return out

