from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from typing import Iterable

import numpy as np

from .plot_utils import configure_matplotlib, save_and_maybe_show


def plot_boundary_heatmap(records: Iterable[dict], output_dir: str | Path) -> Path:
    plt = configure_matplotlib()
    cells = defaultdict(lambda: [0, 0])
    phases = set()
    impulses = set()
    for r in records:
        phase = round(float(r.get("phase_target", 0.0)), 3)
        impulse = round(float(r.get("impulse_target", 0.0)), 3)
        phases.add(phase)
        impulses.add(impulse)
        cells[(phase, impulse)][1] += 1
        if str(r.get("trial_status")) == "recovered":
            cells[(phase, impulse)][0] += 1
    phase_list = sorted(phases)
    impulse_list = sorted(impulses)
    data = np.zeros((len(impulse_list), len(phase_list)))
    for i, impulse in enumerate(impulse_list):
        for j, phase in enumerate(phase_list):
            ok, total = cells[(phase, impulse)]
            data[i, j] = ok / max(total, 1)
    fig, ax = plt.subplots(figsize=(6, 4))
    im = ax.imshow(data, origin="lower", aspect="auto", vmin=0, vmax=1)
    ax.set_xticks(range(len(phase_list)), [str(p) for p in phase_list])
    ax.set_yticks(range(len(impulse_list)), [str(v) for v in impulse_list])
    ax.set_xlabel("Phase target")
    ax.set_ylabel("Impulse [N*s]")
    ax.set_title("Phase/impulse recovery heatmap")
    fig.colorbar(im, ax=ax, label="Recovery rate")
    out = Path(output_dir) / "figures" / "phase_heatmap.png"
    save_and_maybe_show(fig, out)
    return out

