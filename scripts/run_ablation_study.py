#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import random
import statistics
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from typing import Iterable, Mapping

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from a1_experiments.qualified_long_horizon import QualifiedLongHorizonSimulator, load_yaml  # noqa: E402


CONFIG_DIR = ROOT / "ros_ws/src/a1_lateral_recovery/config"
DEFAULT_CONTROLLERS = [
    "symmetric",
    "always_asymmetric",
    "conditional_all_channels",
    "conditional_foot_only",
    "conditional_touchdown_only",
    "conditional_load_only",
    "conditional_lateral_force_only",
    "conditional_no_foot",
    "conditional_no_touchdown",
    "conditional_no_load",
    "conditional_no_lateral_force",
    "optimized_conditional",
]


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def parse_floats(text: str) -> list[float]:
    return [float(x) for x in text.split(",") if x.strip()]


def parse_ints(text: str) -> list[int]:
    return [int(x) for x in text.split(",") if x.strip()]


def phases(n: int) -> list[float]:
    return [i / float(n) for i in range(n)]


def load_param_bundle(path_text: str | None) -> tuple[dict, dict]:
    controller_params = load_yaml(CONFIG_DIR / "controller_params.yaml")
    boundary_params = load_yaml(CONFIG_DIR / "boundary_params.yaml")
    if not path_text:
        return controller_params, boundary_params
    data = load_yaml(Path(path_text))
    if "controller_params" in data or "boundary_params" in data:
        controller_params.update(data.get("controller_params", {}) or {})
        boundary_params.update(data.get("boundary_params", {}) or {})
    else:
        controller_params.update(data)
    return controller_params, boundary_params


def write_rows(path: Path, rows: Iterable[Mapping[str, object]]) -> None:
    rows = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = sorted({k for row in rows for k in row.keys()})
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    with path.with_suffix(".jsonl").open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(dict(row), ensure_ascii=False) + "\n")


def mean_std(values: list[float]) -> tuple[float, float]:
    if not values:
        return 0.0, 0.0
    if len(values) == 1:
        return values[0], 0.0
    return statistics.fmean(values), statistics.stdev(values)


def bootstrap_ci(values: list[float], rng: random.Random, n_boot: int = 1000) -> tuple[float, float]:
    if not values:
        return 0.0, 0.0
    estimates = []
    for _ in range(n_boot):
        sample = [values[rng.randrange(len(values))] for _ in values]
        estimates.append(statistics.fmean(sample))
    estimates.sort()
    lo = estimates[int(0.025 * (len(estimates) - 1))]
    hi = estimates[int(0.975 * (len(estimates) - 1))]
    return lo, hi


def cohens_d(a: list[float], b: list[float]) -> float:
    if len(a) < 2 or len(b) < 2:
        return 0.0
    _, sa = mean_std(a)
    _, sb = mean_std(b)
    pooled = math.sqrt(((len(a) - 1) * sa**2 + (len(b) - 1) * sb**2) / max(1, len(a) + len(b) - 2))
    if pooled == 0.0:
        return 0.0
    return (statistics.fmean(a) - statistics.fmean(b)) / pooled


def cliffs_delta(a: list[float], b: list[float]) -> float:
    if not a or not b:
        return 0.0
    greater = 0
    less = 0
    for x in a:
        for y in b:
            if x > y:
                greater += 1
            elif x < y:
                less += 1
    return (greater - less) / float(len(a) * len(b))


def summarize(rows: list[dict]) -> list[dict]:
    rng = random.Random(20260502)
    grouped: dict[str, list[dict]] = defaultdict(list)
    for row in rows:
        grouped[str(row["controller_type"])].append(row)
    reference = grouped.get("conditional_all_channels", [])
    ref_cost = [float(r["cost_score"]) for r in reference]
    ref_lat = [float(r["lateral_deviation_max"]) for r in reference]
    summary = []
    for controller, items in sorted(grouped.items()):
        recovered = [1.0 if r["trial_status"] == "recovered" else 0.0 for r in items]
        recovery_rate, _ = mean_std(recovered)
        ci_lo, ci_hi = bootstrap_ci(recovered, rng)
        roll_values = [float(r["roll_peak"]) for r in items]
        lat_values = [float(r["lateral_deviation_max"]) for r in items]
        energy_values = [float(r["energy_proxy"]) for r in items]
        alpha_values = [float(r.get("alpha_integral", 0.0)) for r in items]
        cost_values = [float(r["cost_score"]) for r in items]
        roll_mean, roll_std = mean_std(roll_values)
        lat_mean, lat_std = mean_std(lat_values)
        energy_mean, energy_std = mean_std(energy_values)
        alpha_mean, alpha_std = mean_std(alpha_values)
        summary.append(
            {
                "controller_type": controller,
                "trials": len(items),
                "recovered": int(sum(recovered)),
                "recovery_rate": recovery_rate,
                "recovery_rate_ci95_low": ci_lo,
                "recovery_rate_ci95_high": ci_hi,
                "roll_peak_mean": roll_mean,
                "roll_peak_std": roll_std,
                "lateral_deviation_max_mean": lat_mean,
                "lateral_deviation_max_std": lat_std,
                "energy_proxy_mean": energy_mean,
                "energy_proxy_std": energy_std,
                "alpha_integral_mean": alpha_mean,
                "alpha_integral_std": alpha_std,
                "cost_score_mean": statistics.fmean(cost_values) if cost_values else 0.0,
                "cost_score_cliffs_delta_vs_conditional_all_channels": cliffs_delta(cost_values, ref_cost),
                "lateral_deviation_cohens_d_vs_conditional_all_channels": cohens_d(lat_values, ref_lat),
            }
        )
    return summary


def plot_bar(summary: list[dict], key: str, filename: str, ylabel: str, out_dir: Path) -> None:
    controllers = [str(r["controller_type"]) for r in summary]
    values = [float(r[key]) for r in summary]
    fig, ax = plt.subplots(figsize=(10, 4.8))
    ax.bar(controllers, values)
    ax.set_ylabel(ylabel)
    ax.set_xticks(range(len(controllers)), controllers, rotation=30, ha="right")
    fig.tight_layout()
    fig.savefig(out_dir / filename, dpi=180)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Run reduced-order/proxy ablation study.")
    parser.add_argument("--controllers", nargs="+", default=DEFAULT_CONTROLLERS)
    parser.add_argument("--phase-bins", type=int, default=8)
    parser.add_argument("--impulse-values", default="0,1,2,3,4,5,6")
    parser.add_argument("--seeds", default="0,1,2")
    parser.add_argument("--speed", type=float, default=0.35)
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--noise-level", default="none")
    parser.add_argument("--controller-params", default="")
    parser.add_argument("--output-dir", default="outputs/ablation/run_001")
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    controller_params, boundary_params = load_param_bundle(args.controller_params or None)
    sim = QualifiedLongHorizonSimulator(controller_params, boundary_params)
    rows = []
    idx = 0
    for controller in args.controllers:
        for phase in phases(args.phase_bins):
            for impulse in parse_floats(args.impulse_values):
                for seed in parse_ints(args.seeds):
                    row = sim.simulate_disturbance(
                        controller,
                        float(args.speed),
                        float(args.friction),
                        phase,
                        impulse,
                        seed + idx * 997,
                        args.noise_level,
                        f"ablation_{idx:06d}",
                    )
                    row["experiment_family"] = "reduced_order_proxy_ablation"
                    row["git_commit"] = git_commit()
                    rows.append(row)
                    idx += 1

    summary = summarize(rows)
    write_rows(out_dir / "ablation_trials.csv", rows)
    write_rows(out_dir / "ablation_summary.csv", summary)
    plot_bar(summary, "recovery_rate", "ablation_recovery_rate_bar.png", "recovery_rate", out_dir)
    plot_bar(summary, "roll_peak_mean", "ablation_roll_peak_bar.png", "roll_peak [rad]", out_dir)
    plot_bar(summary, "lateral_deviation_max_mean", "ablation_lateral_deviation_bar.png", "lateral_deviation_max [m]", out_dir)
    plot_bar(summary, "energy_proxy_mean", "ablation_energy_bar.png", "energy_proxy", out_dir)
    plot_bar(summary, "alpha_integral_mean", "ablation_alpha_integral_bar.png", "alpha_integral [s]", out_dir)

    best = max(summary, key=lambda r: (float(r["recovery_rate"]), -float(r["cost_score_mean"]))) if summary else None
    report = [
        "# Ablation Study Report",
        "",
        "This is a reduced-order/proxy ablation for screening and trend analysis. It is not full-order or hardware evidence.",
        "",
        f"- git_commit: `{git_commit()}`",
        f"- command: `{ ' '.join(sys.argv) }`",
        f"- trials: `{len(rows)}`",
    ]
    if best:
        report.extend(
            [
                f"- best recovery-rate controller: `{best['controller_type']}`",
                f"- best recovery_rate: `{float(best['recovery_rate']):.3f}`",
                f"- best cost_score_mean: `{float(best['cost_score_mean']):.3f}`",
            ]
        )
    report.extend(
        [
            "",
            "The summary table includes bootstrap 95% confidence intervals, Cohen's d for lateral deviation, and Cliff's delta for cost score against `conditional_all_channels`. These are descriptive statistics; do not overclaim p-value-level significance from this proxy run.",
            "",
        ]
    )
    (out_dir / "ablation_report.md").write_text("\n".join(report), encoding="utf-8")
    (out_dir / "run_metadata.json").write_text(
        json.dumps(
            {
                "experiment_family": "reduced_order_proxy_ablation",
                "git_commit": git_commit(),
                "command": " ".join(sys.argv),
                "note": "Reduced-order/proxy only; full-order PyBullet re-evaluation is required before physical claims.",
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"[ablation] wrote {len(rows)} trials and {len(summary)} summary rows to {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
