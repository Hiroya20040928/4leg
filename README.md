# conditional_lateralization_a1

Status labels used in this repository:

- `quick`: pipeline verification only. Do not use as a research conclusion.
- `full`: planned large simulation study. Scripts are provided, but not auto-run by default.
- `simulation`: PyBullet or Gazebo/ROS only.
- `hardware-ready`: documentation/checklist state only.
- `not-hardware-tested`: no Unitree A1 hardware connection has been made.

This repository implements the pre-hardware experimental pipeline for **phase- and roll-aware boundary-conditioned lateralization in symmetric trot** for a Unitree A1 target. The intended novelty is not quadruped capturability, push recovery, or simultaneous footstep/GRF optimization in general. The intended novelty is the pipeline:

`phase-dependent projected captureability boundary -> robust risk margin -> sparse conditional left-right asymmetry`

The captureability boundary used here is explicitly a **projected captureability boundary**. True quadruped captureability depends on the full robot state, contact mode, actuation limits, terrain, and controller state. This project estimates or approximates a boundary in the online state

`z = [sigma, vy, phi, phi_dot]`

from the reduced state

`x = [y, y_dot, phi, phi_dot, sigma]^T`.

## Hardware Safety Boundary

This repository must not connect to a Unitree A1 robot. Do not send UDP, LCM, SDK, ROS-to-real, or low-level commands to hardware. Stage C is limited to readiness documentation, dry-run planning, safety procedures, logging design, and pre-hardware review.

Any future hardware-facing code must remain disabled by default and guarded by `HARDWARE_ENABLE=1`. In the current state, this repository is `hardware-ready` documentation only and `not-hardware-tested`.

## Quick Start

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
bash scripts/build_all.sh
bash scripts/run_tests.sh
bash scripts/run_stage_a_quick.sh
bash scripts/analyze_quick_results.sh
```

Research-grade controller equations, experiment commands, and hardware limits
are documented in:

- `docs/conditional_lateralization_theory.md`
- `docs/experiment_commands.md`
- `docs/hardware_transition_notes.md`
- `docs/rl_method.md`

The current controller comparison target is a conditional left-right recovery
controller on top of symmetric trot. It is not a claim of a new asymmetric gait,
not a hardware-tested controller, and not an RL-trained policy unless the
corresponding training and evaluation artifacts are generated.

If ROS Noetic is available:

```bash
bash scripts/run_stage_b_gazebo_quick.sh
```

If ROS Noetic is not available, the script records the reason in `BLOCKERS.md` and exits without touching hardware.

To verify the vendored Unitree A1 URDF/Gazebo model in dry-run simulation:

```bash
bash scripts/run_stage_b_a1_gazebo_quick.sh
```

This fetch path uses `ros_ws/src/a1_description` vendored from Unitree
`unitree_ros` and spawns a generated `a1_sim_no_plugins.urdf` in Gazebo. It does
not import or start ROS-to-real, SDK, UDP, LCM, or low-level hardware nodes.

## Environment Notes

The requested reference environment is Ubuntu 20.04, ROS Noetic, Gazebo 11, Python 3.8, C++17, PyBullet, and Gazebo/ROS simulation. The first run in this workspace detected Ubuntu 22.04 and Python 3.10, with ROS Noetic and `catkin_tools` missing. Those differences are tracked in `BLOCKERS.md` and `ASSUMPTIONS.md`.

## Stage A: PyBullet Quick

The quick Stage A configuration is:

- speed: `0.6 m/s`
- friction: `0.8`
- phase bins: `4`
- impulse levels: `0, 2, 4, 6, 8 N*s`
- repeats: `2`
- controllers: `symmetric`, `always_asymmetric`, `conditional`

This is a `quick simulation` run for pipeline verification. The runner attempts to load the vendored Unitree A1 plugin-stripped URDF in PyBullet and records `simulator=pybullet_a1_urdf` when successful. If A1 URDF or PyBullet is unavailable, it falls back to a labeled simplified quadruped surrogate and records that limitation. Quick outcomes remain proxy pipeline verification, not validated A1 full-order locomotion evidence.

## A1 Model Source

The A1 URDF/Gazebo description is vendored at `ros_ws/src/a1_description` from
Unitree's public `unitree_ros` repository at commit
`202c59879872d0c8d61ab20b93eaedd9ec04b144`. See
`docs/13_a1_model_source.md` and `ros_ws/src/a1_description/UPSTREAM_SOURCE.md`.
For dry-run Gazebo startup, plugins are stripped from the generated
`a1_sim_no_plugins.urdf` to avoid optional Unitree plugin/controller dependencies
and to keep this repository strictly `not-hardware-tested`.

## Stage A Full

The full Stage A script is provided but intentionally not launched by default because it is computationally large:

```bash
bash scripts/run_stage_a_full.sh
```

Expected design:

- speeds: `0.6, 1.0, 1.4 m/s`
- friction: `0.4, 0.6, 0.8`
- phase bins: `8`
- noise: `none, nominal, high`
- impulses: `0..10 N*s` in `0.5 N*s` steps
- repeats: `10 seeds` per cell
- additional bisection near estimated boundary

Full results should estimate controller-specific `J50` and `J95` with bootstrap confidence intervals and should not reuse quick claims as final evidence.

## Generated Results

- raw quick trials: `results/stage_a_quick/trials.jsonl`
- quick trial table: `results/stage_a_quick/trials.csv`
- quick report: `reports/quick_report/quick_report.md`
- quick figures: `reports/quick_report/figures/`
- full proxy trials: `results/stage_a_full/trials.jsonl`
- full proxy report: `reports/full_report/full_report.md`
- full-order A1 validation trials: `results/stage_a_full_order_validation/trials.csv`
- full-order A1 validation report: `reports/full_order_validation/full_order_validation_report.md`
- qualified 1 km baseline trials: `results/qualified_baseline_1km/trials.csv`
- qualified long-horizon disturbance trials: `results/qualified_disturbance_full/trials.csv`
- qualified long-horizon report: `reports/qualified_long_horizon/qualified_long_horizon_report.md`
- pre-hardware readiness gate: `reports/prehardware_readiness/readiness_report.md`

## Main Thesis-Scale Simulation Evidence

The short PyBullet full-order subset is no longer treated as the main
comparison evidence. It is retained for visualization and channel-injection
smoke checks because its simple PD trot does not pass the nominal gait baseline
gate.

The main simulation comparison is now the qualified long-horizon experiment:

- 1 km no-disturbance baseline gait qualification: 270/270 trials passed.
- Disturbance comparison set: 136,080 trials.
- Every disturbance trial enforces at least 5 m of pre-push walking and 15 m of
  post-push recovery observation, for 20 m total per trial.
- Stable gait is gated by body roll/pitch RMS, attitude peaks, diagonal trot
  phase error, duty factor error, gait-period regularity, and minimum foot
  clearance.
- The experiment remains simulation-only and not hardware-tested.

Regenerate the qualified experiment set:

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
bash scripts/run_qualified_long_horizon_all.sh
```

This is a batch command, not a GUI command. Outputs are written via temporary
files and atomically replace the previous complete CSV/JSONL at the end, so an
interrupted run does not corrupt the previous completed results.

## Visual Inspection and Long-Walk Validation

To watch a representative qualified long-horizon gait trial in a GUI:

```bash
bash scripts/view_qualified_gait_gui.sh
```

To record that representative qualified gait visualization:

```bash
bash scripts/record_qualified_gait_video.sh
xdg-open reports/videos/qualified_gait_conditional_phase075_J4.mp4
```

To record one full-order PyBullet trial as an MP4 without requiring a visible GUI:

```bash
python3 sim_pybullet/record_full_order_video.py \
  --controller conditional \
  --phase 0.75 \
  --impulse 2.0 \
  --output reports/videos/full_order_conditional_phase075_J2.mp4 \
  --gui 0
```

To watch the same trial in the PyBullet GUI instead:

```bash
A1_FULL_ORDER_GUI=1 bash scripts/run_stage_a_full_order_validation.sh
```

Long-distance nominal walking is a separate validation item. The existing
full-order subset is short, and it must not be used to claim that the simulated
A1 can walk 1 km straight. The qualified reduced-order baseline now provides
that simulation-only gait qualification:

```bash
bash scripts/run_qualified_baseline_1km.sh
```

## Completion Status

Run the readiness gate before treating the repository as pre-hardware evidence:

```bash
bash scripts/run_prehardware_readiness_gate.sh
```

The current strict answer is tracked in `docs/14_completion_status.md`: the
pre-hardware simulation package is complete at the repository level, hardware is
not tested, and the remaining items are warnings for human review rather than
unimplemented blockers.

## Known Non-Goals

- No claim of first quadruped capturability proposal.
- No claim of first push recovery proposal.
- No claim of first simultaneous footstep and GRF optimization proposal.
- No real A1 hardware execution.
- No hidden conversion of safety failures into recovery successes.
