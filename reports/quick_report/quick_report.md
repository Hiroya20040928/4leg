# Quick Report

Status: `quick`, `simulation`, `not-hardware-tested`.

This report is generated from simulation logs only. No Unitree A1 hardware connection was made.

Important: quick results are pipeline verification only and are not research conclusions.

## Simulator Labels

- pybullet_a1_urdf

If the simulator label is not `pybullet_a1_urdf`, the run is not A1 full-order evidence.

## Controller Summary

| controller | trials | recovered | recovery rate | max recovered impulse | mean roll | mean yaw | mean energy proxy |
|---|---:|---:|---:|---:|---:|---:|---:|
| always_asymmetric | 40 | 32 | 0.800 | 6.000 | 0.209 | 0.200 | 2.450 |
| conditional | 40 | 31 | 0.775 | 6.000 | 0.222 | 0.138 | 2.001 |
| symmetric | 40 | 24 | 0.600 | 4.000 | 0.288 | 0.120 | 1.720 |

## Generated Figures

- `figures/recovery_curves.png`
- `figures/phase_heatmap.png`
- `figures/roll_peak.png`
- `figures/energy_proxy.png`
- `figures/yaw_drift.png`

## Full Experiment Needs

- Run the full Stage A matrix with verified A1 URDF/contact parameters before making scientific claims.
- Planned Stage A full base grid is about 136,080 trials: 3 speeds * 3 frictions * 8 phases * 21 impulse levels * 3 noise levels * 3 controllers * 10 repeats.
- Additional near-boundary bisection is about 3,888 trials if 6 extra probes are run for each speed/friction/phase/noise/controller condition.
- Estimate controller-wise J50/J95 with bootstrap confidence intervals.
- Add phase-dependent model residual buffer from full-order simulation.
- Use Stage B Gazebo/ROS to validate controller-in-the-loop behavior.

## Hardware Readiness Needs

- Complete the checklist in `docs/09_stage_c_hardware_readiness_only.md`.
- Verify mass, inertia, impulse calibration, communication latency, and safety equipment.
- Keep hardware communication disabled until a separate human review approves it.

## Implementation Fidelity

- Implemented: projected boundary notation, phase features, roll-aware state, margin gate, three controllers, hybrid stance/swing mapper, safety status, recover/fail logs, quick analysis outputs.
- Simplified: Stage A can load the A1 URDF for visual/dry-run simulation, but outcomes still come from proxy recovery dynamics unless full-order contact/controller fidelity is separately validated.
- Not implemented as full evidence: full-order A1 dynamics, real GRF control, hardware communication, mixed-effects statistics.

## Notes

- Unitree A1 plugin-stripped URDF loaded for visual/dry-run PyBullet simulation
