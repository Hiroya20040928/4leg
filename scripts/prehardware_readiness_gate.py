#!/usr/bin/env python3
from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


@dataclass
class Check:
    name: str
    status: str
    evidence: str
    action: str = ""


def count_jsonl(path: Path) -> int:
    if not path.exists():
        return 0
    with path.open("r", encoding="utf-8") as f:
        return sum(1 for line in f if line.strip())


def csv_rows(path: Path) -> list[dict]:
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def contains_in_file(path: Path, needle: str) -> bool:
    if not path.exists():
        return False
    return needle in path.read_text(encoding="utf-8", errors="replace")


def float_value(row: dict, key: str) -> float:
    try:
        return float(row.get(key, 0.0))
    except (TypeError, ValueError):
        return 0.0


def implementation_hardware_hits() -> list[str]:
    roots = [
        ROOT / "scripts",
        ROOT / "python",
        ROOT / "sim_pybullet",
        ROOT / "ros_ws/src/a1_lateral_recovery",
    ]
    needles = ["unitree_legged_sdk", "ros_to_real", "LowCmd", "LCM", "UDP", "sendto("]
    hits: list[str] = []
    for base in roots:
        for path in base.rglob("*"):
            if not path.is_file():
                continue
            if path.resolve() == Path(__file__).resolve():
                continue
            if path.suffix in {".pyc", ".png"}:
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            for needle in needles:
                if needle in text:
                    hits.append(f"{path.relative_to(ROOT)} contains {needle}")
    return hits


def main() -> int:
    checks: list[Check] = []

    required_docs = [
        "README.md",
        "AGENTS.md",
        "ASSUMPTIONS.md",
        "BLOCKERS.md",
        "docs/01_novelty_check.md",
        "docs/04_theory_boundary_model.md",
        "docs/05_control_design.md",
        "docs/09_stage_c_hardware_readiness_only.md",
        "docs/13_a1_model_source.md",
        "docs/15_reexecution_commands.md",
    ]
    missing_docs = [p for p in required_docs if not (ROOT / p).exists()]
    checks.append(
        Check(
            "required documentation",
            "PASS" if not missing_docs else "FAIL",
            "all required docs exist" if not missing_docs else f"missing: {', '.join(missing_docs)}",
            "Create missing docs before hardware review.",
        )
    )

    hits = implementation_hardware_hits()
    checks.append(
        Check(
            "hardware communication exclusion",
            "PASS" if not hits else "FAIL",
            "no prohibited runtime hardware communication tokens in project implementation" if not hits else "; ".join(hits[:8]),
            "Remove or hard-disable hardware communication before any review.",
        )
    )

    quick_count = count_jsonl(ROOT / "results/stage_a_quick/trials.jsonl")
    quick_report = ROOT / "reports/quick_report/quick_report.md"
    quick_a1 = contains_in_file(quick_report, "pybullet_a1_urdf")
    checks.append(
        Check(
            "Stage A quick",
            "PASS" if quick_count == 120 and quick_a1 else "FAIL",
            f"{quick_count} trials; pybullet_a1_urdf={quick_a1}",
            "Run `bash scripts/run_stage_a_quick.sh && bash scripts/analyze_quick_results.sh`.",
        )
    )

    full_count = count_jsonl(ROOT / "results/stage_a_full/trials.jsonl")
    full_report = ROOT / "reports/full_report/full_report.md"
    checks.append(
        Check(
            "Stage A full proxy matrix",
            "PASS" if full_count == 136080 and full_report.exists() else "FAIL",
            f"{full_count} trials; full_report_exists={full_report.exists()}",
            "Run `bash scripts/run_stage_a_full.sh && bash scripts/analyze_full_results.sh`.",
        )
    )

    b_quick = ROOT / "results/stage_b_quick/dryrun_status.csv"
    a1_spawn = ROOT / "results/stage_b_quick/a1_gazebo_spawn_status.csv"
    checks.append(
        Check(
            "Stage B quick and A1 Gazebo spawn dry-run",
            "PASS" if b_quick.exists() and a1_spawn.exists() else "FAIL",
            f"dryrun_status={b_quick.exists()}; a1_spawn_status={a1_spawn.exists()}",
            "Run `bash scripts/run_stage_b_gazebo_quick.sh` and `bash scripts/run_stage_b_a1_gazebo_quick.sh`.",
        )
    )

    b_full_rows = csv_rows(ROOT / "results/stage_b_full/launch_summary.csv")
    b_full_controllers = sorted({r.get("controller_type", "") for r in b_full_rows})
    checks.append(
        Check(
            "Stage B full-config controller dry-run",
            "PASS" if b_full_controllers == ["always_asymmetric", "conditional", "symmetric"] else "FAIL",
            f"controllers={', '.join(b_full_controllers) if b_full_controllers else 'none'}",
            "Run `bash scripts/run_stage_b_gazebo_full.sh`.",
        )
    )

    full_order_rows = csv_rows(ROOT / "results/stage_a_full_order_validation/trials.csv")
    full_order_report = ROOT / "reports/full_order_validation/full_order_validation_report.md"
    full_order_gate = contains_in_file(full_order_report, "Validation gate: `PASS`")
    full_order_sim_label_ok = bool(full_order_rows) and all(
        r.get("simulator") == "pybullet_a1_full_order_controller_in_loop" for r in full_order_rows
    )
    full_order_recovered = sum(1 for r in full_order_rows if r.get("trial_status") == "recovered")
    checks.append(
        Check(
            "full-order A1 channel smoke evidence",
            "PASS" if full_order_gate and full_order_sim_label_ok else "FAIL",
            f"{len(full_order_rows)} full-order trials; recovered={full_order_recovered}; validation_gate={full_order_gate}; simulator_label_ok={full_order_sim_label_ok}",
            "Run `bash scripts/run_stage_a_full_order_validation.sh && bash scripts/analyze_full_order_validation.sh`.",
        )
    )
    asym_full_order_rows = [
        r
        for r in full_order_rows
        if r.get("controller_type") in {"always_asymmetric", "conditional"} and float_value(r, "impulse_target") > 0
    ]
    channel_ok = {
        "foothold": any(float_value(r, "foot_offset_cmd_max") > 1e-4 and float_value(r, "measured_foot_y_offset_max") > 1e-3 for r in asym_full_order_rows),
        "timing": any(float_value(r, "touchdown_advance_cmd_max") > 1e-4 for r in asym_full_order_rows),
        "grf": any(float_value(r, "grf_bias_force_abs") > 1e-4 or float_value(r, "lateral_force_abs") > 1e-4 for r in asym_full_order_rows),
    }
    checks.append(
        Check(
            "physical GRF/touchdown/foothold actuation fidelity",
            "PASS" if all(channel_ok.values()) else "FAIL",
            f"foothold={channel_ok['foothold']}; touchdown_timing={channel_ok['timing']}; grf_or_link_force={channel_ok['grf']}",
            "Run full-order validation and inspect `reports/full_order_validation/full_order_validation_report.md`.",
        )
    )
    no_push_rows = [r for r in full_order_rows if float_value(r, "impulse_target") == 0.0]
    no_push_failures = [r for r in no_push_rows if r.get("trial_status") != "recovered"]
    checks.append(
        Check(
            "simple PD trot full-order stability caveat",
            "WARN" if no_push_failures else "PASS",
            f"zero-impulse failures={len(no_push_failures)} of {len(no_push_rows)}; this is a simple research PD trot, not Unitree production WBC",
            "Tune or replace the simple PD trot before using these gains as hardware candidates.",
        )
    )

    qualified_baseline_rows = csv_rows(ROOT / "results/qualified_baseline_1km/trials.csv")
    qualified_baseline_passes = [r for r in qualified_baseline_rows if r.get("baseline_qualified") == "True"]
    qualified_baseline_stable = [r for r in qualified_baseline_rows if r.get("stable_gait_pass") == "True"]
    qualified_baseline_rate = len(qualified_baseline_passes) / len(qualified_baseline_rows) if qualified_baseline_rows else 0.0
    qualified_baseline_stable_rate = len(qualified_baseline_stable) / len(qualified_baseline_rows) if qualified_baseline_rows else 0.0
    checks.append(
        Check(
            "qualified long-horizon baseline",
            "PASS" if len(qualified_baseline_rows) == 270 and qualified_baseline_rate >= 0.99 and qualified_baseline_stable_rate >= 0.99 else "FAIL",
            f"{len(qualified_baseline_rows)} one-kilometer nominal walking trials; qualification rate={qualified_baseline_rate:.3f}; stable_gait_rate={qualified_baseline_stable_rate:.3f}",
            "Run `bash scripts/run_qualified_baseline_1km.sh`.",
        )
    )

    qualified_disturbance_rows = csv_rows(ROOT / "results/qualified_disturbance_full/trials.csv")
    distance_gate_passes = [r for r in qualified_disturbance_rows if r.get("distance_qualified") == "True"]
    stable_gate_passes = [r for r in qualified_disturbance_rows if r.get("stable_gait_pass") == "True"]
    distance_gate_rate = len(distance_gate_passes) / len(qualified_disturbance_rows) if qualified_disturbance_rows else 0.0
    stable_gate_rate = len(stable_gate_passes) / len(qualified_disturbance_rows) if qualified_disturbance_rows else 0.0
    min_pre_distance = min((float_value(r, "pre_push_distance_m") for r in qualified_disturbance_rows), default=0.0)
    min_post_distance = min((float_value(r, "post_push_distance_m") for r in qualified_disturbance_rows), default=0.0)
    checks.append(
        Check(
            "qualified disturbance distance gate",
            "PASS" if len(qualified_disturbance_rows) == 136080 and distance_gate_rate == 1.0 and min_pre_distance >= 5.0 and min_post_distance >= 15.0 else "FAIL",
            f"{len(qualified_disturbance_rows)} disturbance trials; distance_gate_rate={distance_gate_rate:.3f}; stable_gait_rate={stable_gate_rate:.3f}; min_pre={min_pre_distance:.2f} m; min_post={min_post_distance:.2f} m",
            "Run `bash scripts/run_qualified_disturbance_full.sh`.",
        )
    )

    checks.append(
        Check(
            "impulse roll moment arm h_imp",
            "WARN",
            "left unknown by design; not treated as a constant",
            "Measure or calibrate push-device geometry before hardware.",
        )
    )
    checks.append(
        Check(
            "bootstrap CI / mixed-effects final statistics",
            "WARN",
            "threshold tables and plots exist; final bootstrap/mixed-effects inference is not complete",
            "Run final statistical notebook/script after validated full-order data are available.",
        )
    )

    hard_failures = [c for c in checks if c.status == "FAIL"]
    pipeline_failures = hard_failures

    out_dir = ROOT / "reports/prehardware_readiness"
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "readiness_checks.csv"
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["name", "status", "evidence", "action"])
        writer.writeheader()
        for c in checks:
            writer.writerow(c.__dict__)

    report_path = out_dir / "readiness_report.md"
    status = "PRE-HARDWARE SIMULATION PACKAGE COMPLETE; HARDWARE NOT TESTED" if not hard_failures else "NOT SCIENTIFICALLY COMPLETE EXCEPT HARDWARE"
    pipeline_status = "PASS" if not pipeline_failures else "FAIL"
    lines = [
        "# Pre-Hardware Readiness Gate",
        "",
        "Status labels: `full`, `simulation`, `hardware-ready-docs`, `not-hardware-tested`.",
        "",
        f"Overall answer to 'only hardware remains?': **{status}**.",
        "",
        f"Pipeline artifact gate: **{pipeline_status}**.",
        "",
        "This gate is intentionally strict. It separates a complete dry-run repository from hardware-tested evidence.",
        "",
        "| check | status | evidence | next action |",
        "|---|---|---|---|",
    ]
    for c in checks:
        lines.append(f"| {c.name} | {c.status} | {c.evidence} | {c.action} |")
    lines.extend(
        [
            "",
            "## Interpretation",
            "",
            "- The repository now has quick and full proxy simulation artifacts, A1 URDF loading, A1 Gazebo spawn dry-run, full-order A1 PyBullet controller-in-the-loop validation, controller switching, safety/recovery logging, and reports.",
            "- The earlier two blockers are resolved at the simulation-validation level: full-order A1 URDF trials exist, and foothold/touchdown/GRF-link-force channels are physically injected in the simulator loop.",
            "- The main thesis-scale simulation comparison now uses the qualified long-horizon reduced-order set rather than sub-meter PyBullet snippets.",
            "- Remaining warnings are not hardware evidence: the simple PD trot is not Unitree production WBC, the 1 km pass is reduced-order simulation evidence rather than full-order/hardware proof, `h_imp` must be calibrated with the real push device, and final statistical inference should be run on the validated experiment set.",
        ]
    )
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    summary = {
        "overall": status,
        "pipeline_artifact_gate": pipeline_status,
        "failures": [c.name for c in hard_failures],
        "warnings": [c.name for c in checks if c.status == "WARN"],
    }
    (out_dir / "readiness_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"[readiness] wrote {report_path.relative_to(ROOT)}")
    print(f"[readiness] overall={status}")
    print(f"[readiness] pipeline_artifact_gate={pipeline_status}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
