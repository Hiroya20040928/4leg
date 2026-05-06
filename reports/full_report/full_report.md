# Full Report

Status: `full`, `simulation`, `not-hardware-tested`.

This report is generated from simulation logs only. No Unitree A1 hardware connection was made.

## Simulator Labels

- pybullet_a1_urdf

If the simulator label is not `pybullet_a1_urdf`, the run is not A1 full-order evidence.

## Controller Summary

| controller | trials | recovered | recovery rate | max recovered impulse | mean roll | mean yaw | mean energy proxy |
|---|---:|---:|---:|---:|---:|---:|---:|
| always_asymmetric | 45360 | 28262 | 0.623 | 7.028 | 0.280 | 0.225 | 2.630 |
| conditional | 45360 | 27234 | 0.600 | 6.852 | 0.297 | 0.165 | 2.210 |
| symmetric | 45360 | 21581 | 0.476 | 6.000 | 0.359 | 0.145 | 1.900 |

## Generated Figures

- `figures/recovery_curves.png`
- `figures/phase_heatmap.png`
- `figures/roll_peak.png`
- `figures/energy_proxy.png`
- `figures/yaw_drift.png`

## Remaining Full Validation Needs

- The configured Stage A full proxy matrix has been run: 3 speeds * 3 frictions * 8 phases * 21 impulse levels * 3 noise levels * 3 controllers * 10 repeats.
- These results are still proxy dynamics. Before scientific claims, validate or replace them with full-order A1 contact/controller simulations.
- Additional near-boundary bisection remains planned: about 3,888 probes if 6 extra probes are run for each speed/friction/phase/noise/controller condition.
- Estimate controller-wise J50/J95 with bootstrap confidence intervals on validated full-order data.
- Add phase-dependent model residual buffer from full-order simulation.
- Use Stage B Gazebo/ROS to validate controller-in-the-loop walking behavior, not only dry-run launch behavior.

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
