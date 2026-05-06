from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path
from typing import Iterable

import numpy as np

from .load_trials import load_trials, write_table
from .plot_utils import configure_matplotlib, save_and_maybe_show


def _as_float(record: dict, key: str, default: float = 0.0) -> float:
    try:
        return float(record.get(key, default))
    except (TypeError, ValueError):
        return default


def _vy_edges(values: list[float], n_bins: int) -> np.ndarray:
    lo, hi = np.quantile(np.asarray(values, dtype=float), [0.01, 0.99])
    if abs(hi - lo) < 1e-9:
        lo -= 0.05
        hi += 0.05
    return np.linspace(float(lo), float(hi), n_bins + 1)


def _empirical_j50(records: Iterable[dict]) -> float:
    by_impulse: dict[float, list[int]] = defaultdict(lambda: [0, 0])
    for record in records:
        impulse = round(_as_float(record, "impulse_target", _as_float(record, "impulse_actual")), 6)
        by_impulse[impulse][1] += 1
        if str(record.get("trial_status")) == "recovered":
            by_impulse[impulse][0] += 1

    j50 = float("nan")
    for impulse in sorted(by_impulse):
        recovered, total = by_impulse[impulse]
        if total and recovered / total >= 0.5:
            j50 = impulse
    return j50


def _fill_missing(surface: np.ndarray) -> np.ndarray:
    filled = surface.copy()

    # First interpolate along phase for each velocity row.
    x = np.arange(filled.shape[1])
    for row_i in range(filled.shape[0]):
        row = filled[row_i]
        ok = np.isfinite(row)
        if ok.sum() == 0:
            continue
        if ok.sum() == 1:
            row[~ok] = row[ok][0]
        else:
            row[~ok] = np.interp(x[~ok], x[ok], row[ok])

    # Then interpolate along velocity for each phase column.
    y = np.arange(filled.shape[0])
    for col_i in range(filled.shape[1]):
        col = filled[:, col_i]
        ok = np.isfinite(col)
        if ok.sum() == 0:
            continue
        if ok.sum() == 1:
            col[~ok] = col[ok][0]
        else:
            col[~ok] = np.interp(y[~ok], y[ok], col[ok])

    return np.nan_to_num(filled, nan=0.0)


def _interpolate_surface(
    phase_axis: np.ndarray,
    vy_axis: np.ndarray,
    surface: np.ndarray,
    n_phase: int = 80,
    n_vy: int = 80,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    fine_phase = np.linspace(float(phase_axis.min()), float(phase_axis.max()), n_phase)
    fine_vy = np.linspace(float(vy_axis.min()), float(vy_axis.max()), n_vy)

    by_phase = np.vstack([np.interp(fine_phase, phase_axis, row) for row in surface])
    by_velocity = np.vstack(
        [np.interp(fine_vy, vy_axis, by_phase[:, phase_i]) for phase_i in range(by_phase.shape[1])]
    ).T
    return fine_phase, fine_vy, by_velocity


def phase_velocity_surface(records: list[dict], controller: str, vy_bins: int) -> tuple[list[dict], np.ndarray, np.ndarray, np.ndarray]:
    rows = [r for r in records if str(r.get("controller_type")) == controller]
    if not rows:
        raise ValueError(f"no records found for controller={controller}")

    phases = sorted({round(_as_float(r, "phase_target"), 6) for r in rows})
    vy_values = [_as_float(r, "vy_before") for r in rows]
    edges = _vy_edges(vy_values, vy_bins)
    centers = 0.5 * (edges[:-1] + edges[1:])

    table_rows: list[dict] = []
    surface = np.full((len(centers), len(phases)), np.nan, dtype=float)
    for phase_i, phase in enumerate(phases):
        phase_rows = [r for r in rows if abs(_as_float(r, "phase_target") - phase) < 1e-9]
        for vy_i, (lo, hi) in enumerate(zip(edges[:-1], edges[1:])):
            if vy_i == len(centers) - 1:
                cell = [r for r in phase_rows if lo <= _as_float(r, "vy_before") <= hi]
            else:
                cell = [r for r in phase_rows if lo <= _as_float(r, "vy_before") < hi]
            j50 = _empirical_j50(cell)
            recovered = sum(1 for r in cell if str(r.get("trial_status")) == "recovered")
            table_rows.append(
                {
                    "controller_type": controller,
                    "phase_target": phase,
                    "vy_bin_min": float(lo),
                    "vy_bin_max": float(hi),
                    "vy_bin_center": float(centers[vy_i]),
                    "n_trials": len(cell),
                    "n_recovered": recovered,
                    "recovery_rate": recovered / max(len(cell), 1),
                    "j50_empirical": j50,
                    "status_label": "simulation-only; not hardware-tested",
                }
            )
            surface[vy_i, phase_i] = j50

    surface = _fill_missing(surface)
    phase_axis = np.asarray(phases + [1.0], dtype=float)
    surface = np.concatenate([surface, surface[:, :1]], axis=1)
    return table_rows, phase_axis, centers, surface


def plot_controller_surface(
    controller: str,
    phase_axis: np.ndarray,
    vy_axis: np.ndarray,
    surface: np.ndarray,
    output_dir: Path,
) -> Path:
    plt = configure_matplotlib(show_gui=False)
    fig = plt.figure(figsize=(9, 6))
    ax = fig.add_subplot(111, projection="3d")
    fine_phase, fine_vy, fine_surface = _interpolate_surface(phase_axis, vy_axis, surface)
    x, y = np.meshgrid(fine_phase, fine_vy)
    surf = ax.plot_surface(x, y, fine_surface, cmap="viridis", linewidth=0.08, edgecolor="0.62", antialiased=True)
    ax.set_title(f"Simulation-only interpolated phase-velocity boundary map ({controller})")
    ax.set_xlabel("Normalized phase sigma [0, 1]")
    ax.set_ylabel("COM lateral velocity vy [m/s]")
    ax.set_zlabel("Empirical J50 recoverable impulse [N*s]")
    ax.view_init(elev=28, azim=-132)
    fig.colorbar(surf, ax=ax, shrink=0.68, pad=0.1, label="J50 [N*s]")
    out = output_dir / "figures" / f"phase_velocity_boundary_3d_{controller}.png"
    save_and_maybe_show(fig, out, show_gui=False)
    plt.close(fig)
    return out


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default="results/stage_a_full/trials.jsonl")
    parser.add_argument("--output", default="reports/full_report")
    parser.add_argument("--controllers", nargs="+", default=["symmetric", "always_asymmetric", "conditional"])
    parser.add_argument("--vy-bins", type=int, default=11)
    args = parser.parse_args()

    records = load_trials(args.input)
    if not records:
        raise SystemExit(f"no records found at {args.input}")

    out = Path(args.output)
    (out / "figures").mkdir(parents=True, exist_ok=True)
    all_rows: list[dict] = []
    figures: list[Path] = []
    for controller in args.controllers:
        table_rows, phase_axis, vy_axis, surface = phase_velocity_surface(records, controller, args.vy_bins)
        all_rows.extend(table_rows)
        figures.append(plot_controller_surface(controller, phase_axis, vy_axis, surface, out))

    write_table(out / "phase_velocity_boundary_3d.csv", all_rows)
    print("[analysis] wrote phase-velocity boundary table:")
    print(out / "phase_velocity_boundary_3d.csv")
    for figure in figures:
        print(f"[analysis] wrote figure: {figure}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
