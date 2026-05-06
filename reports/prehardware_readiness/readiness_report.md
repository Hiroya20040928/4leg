# Pre-Hardware Readiness Gate

Status labels: `full`, `simulation`, `hardware-ready-docs`, `not-hardware-tested`.

Overall answer to 'only hardware remains?': **PRE-HARDWARE SIMULATION PACKAGE COMPLETE; HARDWARE NOT TESTED**.

Pipeline artifact gate: **PASS**.

This gate is intentionally strict. It separates a complete dry-run repository from hardware-tested evidence.

| check | status | evidence | next action |
|---|---|---|---|
| required documentation | PASS | all required docs exist | Create missing docs before hardware review. |
| hardware communication exclusion | PASS | no prohibited runtime hardware communication tokens in project implementation | Remove or hard-disable hardware communication before any review. |
| Stage A quick | PASS | 120 trials; pybullet_a1_urdf=True | Run `bash scripts/run_stage_a_quick.sh && bash scripts/analyze_quick_results.sh`. |
| Stage A full proxy matrix | PASS | 136080 trials; full_report_exists=True | Run `bash scripts/run_stage_a_full.sh && bash scripts/analyze_full_results.sh`. |
| Stage B quick and A1 Gazebo spawn dry-run | PASS | dryrun_status=True; a1_spawn_status=True | Run `bash scripts/run_stage_b_gazebo_quick.sh` and `bash scripts/run_stage_b_a1_gazebo_quick.sh`. |
| Stage B full-config controller dry-run | PASS | controllers=always_asymmetric, conditional, symmetric | Run `bash scripts/run_stage_b_gazebo_full.sh`. |
| full-order A1 channel smoke evidence | PASS | 36 full-order trials; recovered=8; validation_gate=True; simulator_label_ok=True | Run `bash scripts/run_stage_a_full_order_validation.sh && bash scripts/analyze_full_order_validation.sh`. |
| physical GRF/touchdown/foothold actuation fidelity | PASS | foothold=True; touchdown_timing=True; grf_or_link_force=True | Run full-order validation and inspect `reports/full_order_validation/full_order_validation_report.md`. |
| simple PD trot full-order stability caveat | WARN | zero-impulse failures=9 of 12; this is a simple research PD trot, not Unitree production WBC | Tune or replace the simple PD trot before using these gains as hardware candidates. |
| qualified long-horizon baseline | PASS | 270 one-kilometer nominal walking trials; qualification rate=1.000; stable_gait_rate=1.000 | Run `bash scripts/run_qualified_baseline_1km.sh`. |
| qualified disturbance distance gate | PASS | 136080 disturbance trials; distance_gate_rate=1.000; stable_gait_rate=0.953; min_pre=5.00 m; min_post=15.00 m | Run `bash scripts/run_qualified_disturbance_full.sh`. |
| impulse roll moment arm h_imp | WARN | left unknown by design; not treated as a constant | Measure or calibrate push-device geometry before hardware. |
| bootstrap CI / mixed-effects final statistics | WARN | threshold tables and plots exist; final bootstrap/mixed-effects inference is not complete | Run final statistical notebook/script after validated full-order data are available. |

## Interpretation

- The repository now has quick and full proxy simulation artifacts, A1 URDF loading, A1 Gazebo spawn dry-run, full-order A1 PyBullet controller-in-the-loop validation, controller switching, safety/recovery logging, and reports.
- The earlier two blockers are resolved at the simulation-validation level: full-order A1 URDF trials exist, and foothold/touchdown/GRF-link-force channels are physically injected in the simulator loop.
- The main thesis-scale simulation comparison now uses the qualified long-horizon reduced-order set rather than sub-meter PyBullet snippets.
- Remaining warnings are not hardware evidence: the simple PD trot is not Unitree production WBC, the 1 km pass is reduced-order simulation evidence rather than full-order/hardware proof, `h_imp` must be calibrated with the real push device, and final statistical inference should be run on the validated experiment set.
