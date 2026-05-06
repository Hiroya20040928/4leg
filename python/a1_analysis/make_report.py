from __future__ import annotations

import argparse
import shutil
from collections import defaultdict
from pathlib import Path
from statistics import mean

from .failure_breakdown import failure_breakdown
from .load_trials import load_trials, write_table
from .plot_boundary_heatmap import plot_boundary_heatmap
from .plot_energy_proxy import plot_energy_proxy
from .plot_recovery_curves import plot_recovery_curves
from .plot_roll_peak import plot_roll_peak
from .plot_yaw_drift import plot_yaw_drift
from .recovery_logistic import estimate_threshold_table


def controller_summary(records: list[dict]) -> list[dict]:
    grouped = defaultdict(list)
    for r in records:
        grouped[str(r.get("controller_type", "unknown"))].append(r)
    rows = []
    for controller, rows_in in sorted(grouped.items()):
        recovered = [r for r in rows_in if str(r.get("trial_status")) == "recovered"]
        rows.append(
            {
                "controller_type": controller,
                "n_trials": len(rows_in),
                "n_recovered": len(recovered),
                "recovery_rate": len(recovered) / max(len(rows_in), 1),
                "max_recovered_impulse_observed": max([float(r.get("impulse_actual", 0.0)) for r in recovered] or [0.0]),
                "mean_peak_roll": mean([float(r.get("roll_peak", 0.0)) for r in rows_in]),
                "mean_yaw_drift": mean([float(r.get("yaw_drift_max", 0.0)) for r in rows_in]),
                "mean_energy_proxy": mean([float(r.get("energy_proxy", 0.0)) for r in rows_in]),
            }
        )
    return rows


def write_report(records: list[dict], output_dir: Path, label: str, figures: list[Path]) -> None:
    controllers = controller_summary(records)
    simulators = sorted({str(r.get("simulator", "unknown")) for r in records})
    notes = sorted({str(r.get("notes", "")) for r in records if r.get("notes")})
    report_path = output_dir / ("quick_report.md" if label == "quick" else "full_report.md")
    if label == "full":
        full_section_title = "## Remaining Full Validation Needs"
        full_section_lines = [
            "- The configured Stage A full proxy matrix has been run: 3 speeds * 3 frictions * 8 phases * 21 impulse levels * 3 noise levels * 3 controllers * 10 repeats.",
            "- These results are still proxy dynamics. Before scientific claims, validate or replace them with full-order A1 contact/controller simulations.",
            "- Additional near-boundary bisection remains planned: about 3,888 probes if 6 extra probes are run for each speed/friction/phase/noise/controller condition.",
            "- Estimate controller-wise J50/J95 with bootstrap confidence intervals on validated full-order data.",
            "- Add phase-dependent model residual buffer from full-order simulation.",
            "- Use Stage B Gazebo/ROS to validate controller-in-the-loop walking behavior, not only dry-run launch behavior.",
        ]
    else:
        full_section_title = "## Full Experiment Needs"
        full_section_lines = [
            "- Run the full Stage A matrix with verified A1 URDF/contact parameters before making scientific claims.",
            "- Planned Stage A full base grid is about 136,080 trials: 3 speeds * 3 frictions * 8 phases * 21 impulse levels * 3 noise levels * 3 controllers * 10 repeats.",
            "- Additional near-boundary bisection is about 3,888 trials if 6 extra probes are run for each speed/friction/phase/noise/controller condition.",
            "- Estimate controller-wise J50/J95 with bootstrap confidence intervals.",
            "- Add phase-dependent model residual buffer from full-order simulation.",
            "- Use Stage B Gazebo/ROS to validate controller-in-the-loop behavior.",
        ]
    lines = [
        f"# {label.title()} Report",
        "",
        f"Status: `{label}`, `simulation`, `not-hardware-tested`.",
        "",
        "This report is generated from simulation logs only. No Unitree A1 hardware connection was made.",
    ]
    if label == "quick":
        lines.extend(
            [
                "",
                "Important: quick results are pipeline verification only and are not research conclusions.",
            ]
        )
    lines.extend(
        [
            "",
            "## Simulator Labels",
            "",
            *[f"- {s}" for s in simulators],
            "",
            "If the simulator label is not `pybullet_a1_urdf`, the run is not A1 full-order evidence.",
            "",
            "## Controller Summary",
            "",
            "| controller | trials | recovered | recovery rate | max recovered impulse | mean roll | mean yaw | mean energy proxy |",
            "|---|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for row in controllers:
        lines.append(
            "| {controller_type} | {n_trials} | {n_recovered} | {recovery_rate:.3f} | {max_recovered_impulse_observed:.3f} | {mean_peak_roll:.3f} | {mean_yaw_drift:.3f} | {mean_energy_proxy:.3f} |".format(
                **row
            )
        )
    lines.extend(
        [
            "",
            "## Generated Figures",
            "",
            *[f"- `{fig.relative_to(output_dir)}`" for fig in figures],
            "",
            full_section_title,
            "",
            *full_section_lines,
            "",
            "## Hardware Readiness Needs",
            "",
            "- Complete the checklist in `docs/09_stage_c_hardware_readiness_only.md`.",
            "- Verify mass, inertia, impulse calibration, communication latency, and safety equipment.",
            "- Keep hardware communication disabled until a separate human review approves it.",
            "",
            "## Implementation Fidelity",
            "",
            "- Implemented: projected boundary notation, phase features, roll-aware state, margin gate, three controllers, hybrid stance/swing mapper, safety status, recover/fail logs, quick analysis outputs.",
            "- Simplified: Stage A can load the A1 URDF for visual/dry-run simulation, but outcomes still come from proxy recovery dynamics unless full-order contact/controller fidelity is separately validated.",
            "- Not implemented as full evidence: full-order A1 dynamics, real GRF control, hardware communication, mixed-effects statistics.",
            "",
            "## Notes",
            "",
            *[f"- {n}" for n in notes[:10]],
        ]
    )
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--label", default="quick", choices=["quick", "full"])
    args = parser.parse_args()

    records = load_trials(args.input)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    (out / "figures").mkdir(exist_ok=True)
    if not records:
        (out / ("quick_report.md" if args.label == "quick" else "full_report.md")).write_text(
            f"# {args.label.title()} Report\n\nNo records found at `{args.input}`.\n",
            encoding="utf-8",
        )
        return 0

    write_table(out / "trial_summary.csv", records)
    write_table(out / "failure_breakdown.csv", failure_breakdown(records))
    write_table(out / "controller_comparison.csv", controller_summary(records))
    write_table(out / "threshold_estimates.csv", estimate_threshold_table(records))
    if Path(args.input).exists():
        shutil.copyfile(args.input, out / "source_trials.jsonl")

    figures = [
        plot_recovery_curves(records, out),
        plot_boundary_heatmap(records, out),
        plot_roll_peak(records, out),
        plot_energy_proxy(records, out),
        plot_yaw_drift(records, out),
    ]
    write_report(records, out, args.label, figures)
    print(f"[analysis] wrote report to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
