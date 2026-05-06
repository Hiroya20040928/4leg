from __future__ import annotations

import os
from pathlib import Path


def configure_matplotlib(show_gui: bool | None = None):
    if show_gui is None:
        show_gui = os.environ.get("A1_SHOW_GUI", "1").lower() not in {"0", "false", "no"}
    if not show_gui or not os.environ.get("DISPLAY"):
        import matplotlib

        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def save_and_maybe_show(fig, path: str | Path, show_gui: bool | None = None) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(p, dpi=150)
    if show_gui is None:
        show_gui = os.environ.get("A1_SHOW_GUI", "1").lower() not in {"0", "false", "no"}
    if show_gui and os.environ.get("DISPLAY"):
        try:
            import matplotlib.pyplot as plt

            plt.show(block=False)
            plt.pause(0.05)
        except Exception:
            pass

