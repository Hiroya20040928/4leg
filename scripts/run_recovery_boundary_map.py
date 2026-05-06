#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Iterable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from a1_experiments.qualified_long_horizon import QualifiedLongHorizonSimulator, load_yaml  # noqa: E402

CONFIG_DIR = ROOT / "ros_ws/src/a1_lateral_recovery/config"


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def parse_floats(text: str) -> list[float]:
    return [float(x) for x in text.split(",") if x.strip()]


def parse_ints(text: str) -> list[int]:
    return [int(x) for x in text.split(",") if x.strip()]


def phase_values(phase_bins: int) -> list[float]:
    return [i / float(phase_bins) for i in range(phase_bins)]


def write_rows(path: Path, rows: Iterable[dict]) -> None:
    rows = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = sorted({k for row in rows for k in row})
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    with path.with_suffix(".jsonl").open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")


def summarize(rows: list[dict]) -> list[dict]:
    grouped: dict[tuple[str, float, float], list[dict]] = defaultdict(list)
    for row in rows:
        grouped[(row["controller_type"], float(row["phase_target"]), float(row["impulse_target"]))].append(row)
    out = []
    for (controller, phase, impulse), items in sorted(grouped.items()):
        n = len(items)
        recovered = sum(1 for r in items if r["trial_status"] == "recovered")
        reasons = Counter(str(r.get("failure_reason", "none")) for r in items)
        out.append(
            {
                "controller_type": controller,
                "phase_target": phase,
                "impulse_target": impulse,
                "trials": n,
                "recovered": recovered,
                "recovery_rate": recovered / n if n else 0.0,
                "mean_roll_peak": statistics.fmean(float(r["roll_peak"]) for r in items),
                "mean_lateral_deviation_max": statistics.fmean(float(r["lateral_deviation_max"]) for r in items),
                "mean_energy_proxy": statistics.fmean(float(r["energy_proxy"]) for r in items),
                "mean_alpha_integral": statistics.fmean(float(r.get("alpha_integral", 0.0)) for r in items),
                "failure_reason_mode": reasons.most_common(1)[0][0],
            }
        )
    return out


def controller_summary(rows: list[dict]) -> list[dict]:
    grouped: dict[str, list[dict]] = defaultdict(list)
    for row in rows:
        grouped[str(row["controller_type"])].append(row)
    out = []
    for controller, items in sorted(grouped.items()):
        n = len(items)
        recovered = sum(1 for r in items if r["trial_status"] == "recovered")
        out.append(
            {
                "controller_type": controller,
                "trials": n,
                "recovered": recovered,
                "recovery_rate": recovered / n if n else 0.0,
                "mean_roll_peak": statistics.fmean(float(r["roll_peak"]) for r in items),
                "mean_lateral_deviation_max": statistics.fmean(float(r["lateral_deviation_max"]) for r in items),
                "mean_energy_proxy": statistics.fmean(float(r["energy_proxy"]) for r in items),
                "mean_alpha_integral": statistics.fmean(float(r.get("alpha_integral", 0.0)) for r in items),
            }
        )
    return out


def plot_heatmap(summary: list[dict], out_dir: Path, value: str = "recovery_rate", filename_pattern: str | None = None) -> None:
    by_controller: dict[str, list[dict]] = defaultdict(list)
    for row in summary:
        by_controller[str(row["controller_type"])].append(row)
    for controller, items in by_controller.items():
        phases = sorted({float(r["phase_target"]) for r in items})
        impulses = sorted({float(r["impulse_target"]) for r in items})
        grid = np.full((len(impulses), len(phases)), np.nan)
        for r in items:
            i = impulses.index(float(r["impulse_target"]))
            j = phases.index(float(r["phase_target"]))
            grid[i, j] = float(r[value])
        fig, ax = plt.subplots(figsize=(9, 5))
        im = ax.imshow(grid, origin="lower", aspect="auto", vmin=0.0 if "rate" in value else None, vmax=1.0 if "rate" in value else None)
        ax.set_xticks(range(len(phases)), [f"{p:.2f}" for p in phases], rotation=45)
        ax.set_yticks(range(len(impulses)), [f"{x:.1f}" for x in impulses])
        ax.set_xlabel("phase_target")
        ax.set_ylabel("impulse_target [Ns]")
        ax.set_title(f"{value}: {controller}")
        fig.colorbar(im, ax=ax)
        fig.tight_layout()
        filename = filename_pattern.format(controller=controller, value=value) if filename_pattern else f"phase_impulse_heatmap_{controller}.png"
        fig.savefig(out_dir / filename, dpi=180)
        plt.close(fig)


def plot_single_heatmap(summary: list[dict], out_dir: Path, controller: str, value: str, filename: str) -> None:
    items = [r for r in summary if str(r["controller_type"]) == controller]
    if not items:
        return
    phases = sorted({float(r["phase_target"]) for r in items})
    impulses = sorted({float(r["impulse_target"]) for r in items})
    grid = np.full((len(impulses), len(phases)), np.nan)
    for r in items:
        i = impulses.index(float(r["impulse_target"]))
        j = phases.index(float(r["phase_target"]))
        grid[i, j] = float(r[value])
    fig, ax = plt.subplots(figsize=(9, 5))
    im = ax.imshow(grid, origin="lower", aspect="auto")
    ax.set_xticks(range(len(phases)), [f"{p:.2f}" for p in phases], rotation=45)
    ax.set_yticks(range(len(impulses)), [f"{x:.1f}" for x in impulses])
    ax.set_xlabel("phase_target")
    ax.set_ylabel("impulse_target [Ns]")
    ax.set_title(f"{value}: {controller}")
    fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(out_dir / filename, dpi=180)
    plt.close(fig)


def plot_failure_reason_map(summary: list[dict], out_dir: Path, controller: str, filename: str) -> None:
    items = [r for r in summary if str(r["controller_type"]) == controller]
    if not items:
        return
    phases = sorted({float(r["phase_target"]) for r in items})
    impulses = sorted({float(r["impulse_target"]) for r in items})
    reasons = sorted({str(r["failure_reason_mode"]) for r in items})
    reason_to_code = {reason: i for i, reason in enumerate(reasons)}
    grid = np.full((len(impulses), len(phases)), np.nan)
    for r in items:
        i = impulses.index(float(r["impulse_target"]))
        j = phases.index(float(r["phase_target"]))
        grid[i, j] = reason_to_code[str(r["failure_reason_mode"])]
    fig, ax = plt.subplots(figsize=(9, 5))
    im = ax.imshow(grid, origin="lower", aspect="auto", cmap="tab20")
    ax.set_xticks(range(len(phases)), [f"{p:.2f}" for p in phases], rotation=45)
    ax.set_yticks(range(len(impulses)), [f"{x:.1f}" for x in impulses])
    ax.set_xlabel("phase_target")
    ax.set_ylabel("impulse_target [Ns]")
    ax.set_title(f"failure_reason_mode: {controller}")
    cbar = fig.colorbar(im, ax=ax, ticks=list(reason_to_code.values()))
    cbar.ax.set_yticklabels(reasons)
    fig.tight_layout()
    fig.savefig(out_dir / filename, dpi=180)
    plt.close(fig)


def plot_delta(summary: list[dict], out_dir: Path, a: str, b: str, filename: str) -> None:
    lookup = {(r["controller_type"], r["phase_target"], r["impulse_target"]): r for r in summary}
    points = [(phase, impulse) for (ctrl, phase, impulse) in lookup if ctrl == a and (b, phase, impulse) in lookup]
    if not points:
        return
    phases = sorted({p for p, _ in points})
    impulses = sorted({i for _, i in points})
    grid = np.full((len(impulses), len(phases)), np.nan)
    for phase, impulse in points:
        grid[impulses.index(impulse), phases.index(phase)] = float(lookup[(a, phase, impulse)]["recovery_rate"]) - float(lookup[(b, phase, impulse)]["recovery_rate"])
    fig, ax = plt.subplots(figsize=(9, 5))
    im = ax.imshow(grid, origin="lower", aspect="auto", cmap="coolwarm", vmin=-1, vmax=1)
    ax.set_xticks(range(len(phases)), [f"{p:.2f}" for p in phases], rotation=45)
    ax.set_yticks(range(len(impulses)), [f"{x:.1f}" for x in impulses])
    ax.set_xlabel("phase_target")
    ax.set_ylabel("impulse_target [Ns]")
    ax.set_title(f"recovery_rate delta: {a} - {b}")
    fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(out_dir / filename, dpi=180)
    plt.close(fig)


def run_grid(args: argparse.Namespace) -> tuple[list[dict], list[dict]]:
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    controller_params = load_yaml(Path(args.controller_params))
    boundary_params = load_yaml(Path(args.boundary_params))
    sim = QualifiedLongHorizonSimulator(controller_params, boundary_params)
    rows: list[dict] = []
    idx = 0
    for controller in args.controllers:
        for speed in parse_floats(args.speeds):
            for friction in parse_floats(args.frictions):
                for phase in phase_values(args.phase_bins):
                    for impulse in parse_floats(args.impulse_values):
                        for seed in parse_ints(args.seeds):
                            row = sim.simulate_disturbance(
                                controller,
                                speed,
                                friction,
                                phase,
                                impulse,
                                seed + idx * 1009,
                                args.noise_level,
                                f"boundary_{idx:06d}",
                            )
                            row["experiment_family"] = "reduced_order_proxy_boundary_map"
                            row["git_commit"] = git_commit()
                            rows.append(row)
                            idx += 1
    write_rows(out_dir / "recovery_boundary.csv", rows)
    summary = summarize(rows)
    write_rows(out_dir / "recovery_boundary_summary.csv", summary)
    write_rows(out_dir / "controller_summary.csv", controller_summary(rows))
    plot_heatmap(summary, out_dir, "recovery_rate", "phase_impulse_heatmap_{controller}.png")
    plot_heatmap(summary, out_dir, "mean_roll_peak", "phase_impulse_heatmap_{controller}_roll_peak.png")
    plot_heatmap(summary, out_dir, "mean_lateral_deviation_max", "phase_impulse_heatmap_{controller}_lateral_deviation.png")
    plot_heatmap(summary, out_dir, "mean_energy_proxy", "phase_impulse_heatmap_{controller}_energy.png")
    plot_single_heatmap(summary, out_dir, "conditional_all_channels", "mean_alpha_integral", "alpha_activation_map.png")
    plot_failure_reason_map(summary, out_dir, "conditional_all_channels", "failure_reason_map.png")
    plot_delta(summary, out_dir, "conditional_all_channels", "symmetric", "delta_recovery_map_conditional_minus_symmetric.png")
    plot_delta(summary, out_dir, "optimized_conditional", "conditional_all_channels", "delta_recovery_map_optimized_minus_handtuned.png")
    plot_delta(summary, out_dir, "learned_alpha_conditional", "optimized_conditional", "delta_recovery_map_learned_minus_optimized.png")
    metadata = {
        "experiment_family": "reduced_order_proxy_boundary_map",
        "git_commit": git_commit(),
        "command": " ".join(sys.argv),
        "controllers": args.controllers,
        "note": "Reduced-order/proxy map for exploration and condition design; do not mix with full-order PyBullet evidence.",
    }
    (out_dir / "run_metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return rows, summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--controllers", nargs="+", default=["symmetric", "always_asymmetric", "conditional_all_channels", "optimized_conditional", "learned_alpha_conditional"])
    parser.add_argument("--phase-bins", type=int, default=16)
    parser.add_argument("--impulse-values", default="0,1,2,3,4,5,6,7,8")
    parser.add_argument("--speeds", default="0.25,0.35,0.50")
    parser.add_argument("--frictions", default="0.5,0.8,1.0")
    parser.add_argument("--seeds", default="0,1,2")
    parser.add_argument("--noise-level", default="none")
    parser.add_argument("--controller-params", default=str(CONFIG_DIR / "controller_params.yaml"))
    parser.add_argument("--boundary-params", default=str(CONFIG_DIR / "boundary_params.yaml"))
    parser.add_argument("--output-dir", default="outputs/reduced_order_proxy_boundary_map/run_001")
    args = parser.parse_args()
    rows, summary = run_grid(args)
    print(f"[boundary-map] wrote {len(rows)} rows and {len(summary)} summary rows to {args.output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
