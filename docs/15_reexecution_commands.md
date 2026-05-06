# Reexecution Commands

All commands assume the repository root:

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
```

## Environment And Tests

```bash
bash scripts/build_all.sh
bash scripts/run_tests.sh
```

## Main Thesis-Scale Simulation

Run the entire distance-qualified simulation set:

```bash
bash scripts/run_qualified_long_horizon_all.sh
```

This is a numerical batch run, not a GUI run. It writes each output file through
a temporary file and atomically replaces the previous complete file at the end.
If interrupted, the previous complete CSV/JSONL remains valid; a hidden
`.trials.csv.tmp` or `.trials.jsonl.tmp` file may be left and can be deleted.

Equivalent step-by-step commands:

```bash
bash scripts/run_qualified_baseline_1km.sh
bash scripts/run_qualified_disturbance_full.sh
bash scripts/analyze_qualified_long_horizon.sh
```

Outputs:

- `results/qualified_baseline_1km/trials.csv`
- `results/qualified_baseline_1km/trials.jsonl`
- `results/qualified_disturbance_full/trials.csv`
- `results/qualified_disturbance_full/trials.jsonl`
- `reports/qualified_long_horizon/qualified_long_horizon_report.md`
- `reports/qualified_long_horizon/controller_summary.csv`

## Visualization / PyBullet Smoke Evidence

View a representative qualified long-horizon gait trial in a GUI:

```bash
bash scripts/view_qualified_gait_gui.sh
```

Record the same representative qualified gait visualization to MP4:

```bash
bash scripts/record_qualified_gait_video.sh
xdg-open reports/videos/qualified_gait_conditional_phase075_J4.mp4
```

The qualified long-horizon experiment is reduced-order. Its GUI viewer is a
diagnostic visualization of the selected logged trial, not a real-time replay of
all 136,080 batch trials.

Record a short full-order visualization video:

```bash
python3 sim_pybullet/record_full_order_video.py \
  --controller conditional \
  --phase 0.75 \
  --impulse 2.0 \
  --output reports/videos/full_order_conditional_phase075_J2.mp4 \
  --gui 0
```

Open the recorded video:

```bash
xdg-open reports/videos/full_order_conditional_phase075_J2.mp4
```

Run the short PyBullet full-order controller-in-the-loop smoke check:

```bash
bash scripts/run_stage_a_full_order_validation.sh
bash scripts/analyze_full_order_validation.sh
```

This smoke check is not the main long-distance gait evidence.

## Legacy Proxy / Dry-Run Commands

Quick proxy pipeline:

```bash
bash scripts/run_stage_a_quick.sh
bash scripts/analyze_quick_results.sh
```

Legacy full proxy matrix:

```bash
bash scripts/run_stage_a_full.sh
bash scripts/analyze_full_results.sh
```

Gazebo/ROS dry-run checks:

```bash
bash scripts/run_stage_b_gazebo_quick.sh
bash scripts/run_stage_b_a1_gazebo_quick.sh
bash scripts/run_stage_b_gazebo_full.sh
```

Pre-hardware readiness gate:

```bash
bash scripts/run_prehardware_readiness_gate.sh
```

## Scope

The qualified long-horizon set supports simulation-only thesis comparisons. It
does not prove Unitree A1 hardware performance and does not replace real-machine
validation.
