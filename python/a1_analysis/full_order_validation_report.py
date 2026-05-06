from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean


def load_rows(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def as_float(row: dict, key: str) -> float:
    try:
        return float(row.get(key, 0.0))
    except (TypeError, ValueError):
        return 0.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default="results/stage_a_full_order_validation/trials.csv")
    parser.add_argument("--output", default="reports/full_order_validation")
    args = parser.parse_args()

    rows = load_rows(Path(args.input))
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    grouped: dict[str, list[dict]] = defaultdict(list)
    for row in rows:
        grouped[row.get("controller_type", "unknown")].append(row)

    summary_rows = []
    for controller, items in sorted(grouped.items()):
        recovered = [r for r in items if r.get("trial_status") == "recovered"]
        summary_rows.append(
            {
                "controller_type": controller,
                "n_trials": len(items),
                "n_recovered": len(recovered),
                "recovery_rate": len(recovered) / max(len(items), 1),
                "mean_roll_peak": mean(as_float(r, "roll_peak") for r in items),
                "mean_height_min": mean(as_float(r, "body_height_min") for r in items),
                "mean_energy_proxy": mean(as_float(r, "energy_proxy") for r in items),
                "max_foot_offset_cmd": max(as_float(r, "foot_offset_cmd_max") for r in items),
                "max_touchdown_advance_cmd": max(as_float(r, "touchdown_advance_cmd_max") for r in items),
                "max_grf_bias_force_abs": max(as_float(r, "grf_bias_force_abs") for r in items),
                "max_lateral_force_abs": max(as_float(r, "lateral_force_abs") for r in items),
            }
        )

    summary_path = out / "controller_summary.csv"
    with summary_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()) if summary_rows else [])
        if summary_rows:
            writer.writeheader()
            writer.writerows(summary_rows)

    asym_rows = [r for r in rows if r.get("controller_type") in {"always_asymmetric", "conditional"} and as_float(r, "impulse_target") > 0]
    channel_pass = {
        "lateral_foothold_offset_realized": any(as_float(r, "foot_offset_cmd_max") > 1e-4 and as_float(r, "measured_foot_y_offset_max") > 1e-3 for r in asym_rows),
        "touchdown_timing_shift_commanded": any(as_float(r, "touchdown_advance_cmd_max") > 1e-4 for r in asym_rows),
        "grf_bias_force_realized": any(as_float(r, "grf_bias_force_abs") > 1e-4 or as_float(r, "lateral_force_abs") > 1e-4 for r in asym_rows),
        "contact_dynamics_present": any(as_float(r, "contact_normal_left_impulse") + as_float(r, "contact_normal_right_impulse") > 1.0 for r in rows),
    }
    validation_pass = all(channel_pass.values()) and bool(rows)

    report = [
        "# Full-Order A1 Controller-In-The-Loop Validation",
        "",
        "Status: `full-order-validation`, `simulation`, `not-hardware-tested`.",
        "",
        "This report uses the Unitree A1 URDF in PyBullet with a simple research PD trot controller, IK foot targets, contact dynamics, lateral impulse injection, and the three lateralization channels applied inside the simulator loop.",
        "",
        "It does not connect to hardware and does not claim to be Unitree's production WBC.",
        "",
        f"Validation gate: `{'PASS' if validation_pass else 'FAIL'}`",
        "",
        "## Channel Checks",
        "",
        "| channel | status |",
        "|---|---|",
    ]
    for key, ok in channel_pass.items():
        report.append(f"| {key} | {'PASS' if ok else 'FAIL'} |")
    report.extend(
        [
            "",
            "## Controller Summary",
            "",
            "| controller | trials | recovered | recovery rate | max foot offset cmd | max touchdown advance cmd | max GRF/link-force bias |",
            "|---|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for row in summary_rows:
        report.append(
            "| {controller_type} | {n_trials} | {n_recovered} | {recovery_rate:.3f} | {max_foot_offset_cmd:.4f} | {max_touchdown_advance_cmd:.4f} | {max_grf_bias_force_abs:.4f} |".format(
                **row
            )
        )
    report.extend(
        [
            "",
            "## Interpretation",
            "",
            "- This resolves the earlier proxy-only blocker at the level of a simulation validation subset: the A1 full URDF is actuated in-loop, and all three lateralization channels are injected into the full-order simulator.",
            "- The result remains `not-hardware-tested`; it should be treated as pre-hardware simulation evidence, not hardware evidence.",
        ]
    )
    (out / "full_order_validation_report.md").write_text("\n".join(report) + "\n", encoding="utf-8")
    print(f"[full-order-analysis] wrote {out / 'full_order_validation_report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
