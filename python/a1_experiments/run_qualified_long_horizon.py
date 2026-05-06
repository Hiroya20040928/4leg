#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

from a1_experiments.qualified_long_horizon import (
    QualifiedLongHorizonSimulator,
    load_yaml,
    phase_bins,
    impulse_range,
    read_csv,
    write_jsonl,
    write_report,
    write_table,
)


ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = ROOT / "ros_ws/src/a1_lateral_recovery/config"


def build_simulator() -> QualifiedLongHorizonSimulator:
    return QualifiedLongHorizonSimulator(
        controller_params=load_yaml(CONFIG_DIR / "controller_params.yaml"),
        boundary_params=load_yaml(CONFIG_DIR / "boundary_params.yaml"),
    )


def run_baseline(output: Path, repeats: int) -> list[dict]:
    sim = build_simulator()
    rows = []
    speeds = [0.6, 1.0, 1.4]
    frictions = [0.4, 0.6, 0.8]
    controllers = ["symmetric", "always_asymmetric", "conditional"]
    trial_index = 0
    for controller in controllers:
        for speed in speeds:
            for friction in frictions:
                for repeat in range(repeats):
                    seed = 700000 + trial_index * 13 + repeat
                    rows.append(
                        sim.simulate_baseline(
                            controller_type=controller,
                            speed=speed,
                            friction=friction,
                            seed=seed,
                            trial_id=f"baseline_{trial_index:06d}",
                        )
                    )
                    trial_index += 1
    write_table(output / "trials.csv", rows)
    write_jsonl(output / "trials.jsonl", rows)
    print(f"[qualified-baseline] wrote {len(rows)} trials to {output}")
    return rows


def run_disturbance(output: Path, repeats: int, noise_levels: list[str]) -> list[dict]:
    sim = build_simulator()
    rows = []
    speeds = [0.6, 1.0, 1.4]
    frictions = [0.4, 0.6, 0.8]
    controllers = ["symmetric", "always_asymmetric", "conditional"]
    phases = phase_bins(8)
    impulses = impulse_range(0.0, 10.0, 0.5)
    trial_index = 0
    for speed in speeds:
        for friction in frictions:
            for noise in noise_levels:
                for controller in controllers:
                    for phase in phases:
                        for impulse in impulses:
                            for repeat in range(repeats):
                                seed = 800000 + trial_index * 17 + repeat
                                rows.append(
                                    sim.simulate_disturbance(
                                        controller_type=controller,
                                        speed=speed,
                                        friction=friction,
                                        phase_target=phase,
                                        impulse_target=impulse,
                                        seed=seed,
                                        noise_level=noise,
                                        trial_id=f"qualified_{trial_index:06d}",
                                    )
                                )
                                trial_index += 1
    write_table(output / "trials.csv", rows)
    write_jsonl(output / "trials.jsonl", rows)
    print(f"[qualified-disturbance] wrote {len(rows)} trials to {output}")
    return rows


def main() -> int:
    parser = argparse.ArgumentParser(description="Run distance-qualified long-horizon simulation experiments.")
    parser.add_argument("--mode", choices=["baseline", "disturbance", "all", "report"], default="all")
    parser.add_argument("--baseline-output", default="results/qualified_baseline_1km")
    parser.add_argument("--disturbance-output", default="results/qualified_disturbance_full")
    parser.add_argument("--report-output", default="reports/qualified_long_horizon")
    parser.add_argument("--baseline-repeats", type=int, default=10)
    parser.add_argument("--disturbance-repeats", type=int, default=10)
    parser.add_argument("--noise-levels", default="none,nominal,high")
    args = parser.parse_args()

    baseline_output = Path(args.baseline_output)
    disturbance_output = Path(args.disturbance_output)
    report_output = Path(args.report_output)
    noise_levels = [item.strip() for item in args.noise_levels.split(",") if item.strip()]

    if args.mode in {"baseline", "all"}:
        baseline_rows = run_baseline(baseline_output, repeats=args.baseline_repeats)
    else:
        baseline_rows = read_csv(baseline_output / "trials.csv") if (baseline_output / "trials.csv").exists() else []

    if args.mode in {"disturbance", "all"}:
        disturbance_rows = run_disturbance(disturbance_output, repeats=args.disturbance_repeats, noise_levels=noise_levels)
    else:
        disturbance_rows = read_csv(disturbance_output / "trials.csv") if (disturbance_output / "trials.csv").exists() else []

    if args.mode in {"all", "report"}:
        if not baseline_rows:
            baseline_rows = read_csv(baseline_output / "trials.csv")
        if not disturbance_rows:
            disturbance_rows = read_csv(disturbance_output / "trials.csv")
        write_report(report_output, baseline_rows, disturbance_rows)
        print(f"[qualified-report] wrote report to {report_output}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
