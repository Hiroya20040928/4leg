#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import random
import statistics
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from a1_experiments.qualified_long_horizon import QualifiedLongHorizonSimulator, load_yaml  # noqa: E402

CONFIG_DIR = ROOT / "ros_ws/src/a1_lateral_recovery/config"
PARAM_RANGES = {
    "kJ": (0.001, 0.05),
    "kv": (0.0, 0.08),
    "kphi": (0.0, 0.20),
    "kw": (0.0, 0.08),
    "cv": (0.0, 0.08),
    "cw": (0.0, 0.06),
    "lphi": (0.0, 2.0),
    "lw": (0.0, 0.40),
    "max_lateral_foot_offset": (0.015, 0.080),
    "max_touchdown_advance": (0.005, 0.080),
    "max_grf_bias": (0.03, 0.30),
    "delta_on": (0.1, 1.2),
    "delta_off": (0.2, 1.6),
    "alpha_smoothing": (0.02, 0.40),
}


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def sample_params(rng: random.Random, base_controller: dict, base_boundary: dict) -> tuple[dict, dict]:
    controller = dict(base_controller)
    boundary = dict(base_boundary)
    for key, (lo, hi) in PARAM_RANGES.items():
        value = rng.uniform(lo, hi)
        if key in {"delta_on", "delta_off", "alpha_smoothing"}:
            boundary[key] = value
        else:
            controller[key] = value
    if float(boundary["delta_off"]) <= float(boundary["delta_on"]):
        boundary["delta_off"] = min(1.6, float(boundary["delta_on"]) + 0.2)
        if float(boundary["delta_off"]) <= float(boundary["delta_on"]):
            boundary["delta_on"] = max(0.1, float(boundary["delta_off"]) - 0.1)
    controller.update(
        {
            "enable_foot_offset_channel": True,
            "enable_touchdown_advance_channel": True,
            "enable_load_bias_channel": True,
            "enable_lateral_force_channel": True,
        }
    )
    return controller, boundary


def evaluate(controller_params: dict, boundary_params: dict, seed: int) -> dict:
    sim = QualifiedLongHorizonSimulator(controller_params, boundary_params)
    rows = []
    phases = [0.0, 0.25, 0.5, 0.75]
    impulses = [0.0, 2.0, 4.0, 6.0]
    for i, phase in enumerate(phases):
        for j, impulse in enumerate(impulses):
            rows.append(sim.simulate_disturbance("optimized_conditional", 0.35, 0.8, phase, impulse, seed + 31 * i + j, "none", f"opt_{i}_{j}"))
    baseline = [sim.simulate_baseline("optimized_conditional", 0.35, 0.8, seed + 9000, "baseline")]
    n = len(rows)
    recovery_rate = sum(1 for r in rows if r["trial_status"] == "recovered") / n
    fall_rate = sum(1 for r in rows if r["safety_status"] != "ok") / n
    mean = lambda key: statistics.fmean(float(r[key]) for r in rows)
    nominal_penalty = statistics.fmean(
        abs(float(r["final_y"])) + float(r["yaw_drift_max"]) + float(r.get("energy_proxy", 1.0)) * 0.01
        for r in baseline
    )
    score = (
        10.0 * (1.0 - recovery_rate)
        + 2.0 * mean("roll_peak")
        + 2.0 * mean("lateral_deviation_max")
        + 1.0 * mean("yaw_drift_max")
        + 0.05 * mean("energy_proxy")
        + 0.2 * mean("alpha_integral")
        + 20.0 * fall_rate
        + 5.0 * nominal_penalty
    )
    return {
        "score": score,
        "recovery_rate": recovery_rate,
        "fall_rate": fall_rate,
        "mean_roll_peak": mean("roll_peak"),
        "mean_lateral_deviation_max": mean("lateral_deviation_max"),
        "mean_yaw_drift_max": mean("yaw_drift_max"),
        "mean_energy_proxy": mean("energy_proxy"),
        "mean_alpha_integral": mean("alpha_integral"),
        "nominal_gait_penalty": nominal_penalty,
    }


def write_csv(path: Path, rows: list[dict]) -> None:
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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--method", choices=["random", "optuna", "cmaes"], default="random")
    parser.add_argument("--trials", type=int, default=50)
    parser.add_argument("--controllers", default="optimized_conditional")
    parser.add_argument("--output-dir", default="outputs/param_optimization/random_001")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    if args.method != "random":
        print(f"[optimize] method={args.method} requested but random search is the dependency-free implemented fallback.")
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    base_controller = load_yaml(CONFIG_DIR / "controller_params.yaml")
    base_boundary = load_yaml(CONFIG_DIR / "boundary_params.yaml")
    rng = random.Random(args.seed)
    trial_rows = []
    best: tuple[float, dict, dict, dict] | None = None
    default_metrics = evaluate(dict(base_controller), dict(base_boundary), args.seed)
    for trial in range(args.trials):
        controller, boundary = sample_params(rng, base_controller, base_boundary)
        metrics = evaluate(controller, boundary, args.seed + trial * 1000)
        row = {"trial_number": trial, "git_commit": git_commit(), **metrics, **{f"param_{k}": v for k, v in controller.items() if k in PARAM_RANGES}, **{f"param_{k}": v for k, v in boundary.items() if k in PARAM_RANGES}}
        trial_rows.append(row)
        if best is None or metrics["score"] < best[0]:
            best = (float(metrics["score"]), controller, boundary, metrics)
    assert best is not None
    best_score, best_controller, best_boundary, best_metrics = best
    with (out_dir / "best_params.yaml").open("w", encoding="utf-8") as f:
        yaml.safe_dump(
            {
                "controller_params": best_controller,
                "boundary_params": best_boundary,
                "metadata": {
                    "method": "random",
                    "score": best_score,
                    "git_commit": git_commit(),
                    "note": "Simulation-optimized parameters; must be re-evaluated in full-order PyBullet and must not be used directly on hardware.",
                },
            },
            f,
            sort_keys=True,
        )
    write_csv(out_dir / "trials.csv", trial_rows)
    write_csv(out_dir / "best_vs_default_summary.csv", [{"label": "default", **default_metrics}, {"label": "best_random", **best_metrics}])
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot([r["trial_number"] for r in trial_rows], [r["score"] for r in trial_rows], marker="o", linewidth=1)
    ax.set_xlabel("trial")
    ax.set_ylabel("score")
    ax.set_title("Random search history")
    fig.tight_layout()
    fig.savefig(out_dir / "optuna_history.png", dpi=180)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 4))
    names = ["recovery_rate", "mean_roll_peak", "mean_lateral_deviation_max", "mean_alpha_integral"]
    ax.bar(range(len(names)), [best_metrics[n] for n in names])
    ax.set_xticks(range(len(names)), names, rotation=25, ha="right")
    ax.set_title("Best parameter metrics")
    fig.tight_layout()
    fig.savefig(out_dir / "param_importance.png", dpi=180)
    plt.close(fig)
    (out_dir / "best_vs_default_report.md").write_text(
        "# Best vs default report\n\n"
        "This is a reduced-order/proxy random-search result. It is not hardware evidence.\n\n"
        f"- default score: {default_metrics['score']:.6f}\n"
        f"- best score: {best_metrics['score']:.6f}\n"
        f"- best recovery rate: {best_metrics['recovery_rate']:.3f}\n",
        encoding="utf-8",
    )
    print(f"[optimize] best score={best_score:.6f}; wrote {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
