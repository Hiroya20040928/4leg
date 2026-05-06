# Full-Order A1 Controller-In-The-Loop Validation

Status: `full-order-validation`, `simulation`, `not-hardware-tested`.

This report uses the Unitree A1 URDF in PyBullet with a simple research PD trot controller, IK foot targets, contact dynamics, lateral impulse injection, and the three lateralization channels applied inside the simulator loop.

It does not connect to hardware and does not claim to be Unitree's production WBC.

Validation gate: `PASS`

## Channel Checks

| channel | status |
|---|---|
| lateral_foothold_offset_realized | PASS |
| touchdown_timing_shift_commanded | PASS |
| grf_bias_force_realized | PASS |
| contact_dynamics_present | PASS |

## Controller Summary

| controller | trials | recovered | recovery rate | max foot offset cmd | max touchdown advance cmd | max GRF/link-force bias |
|---|---:|---:|---:|---:|---:|---:|
| always_asymmetric | 12 | 2 | 0.167 | 0.0450 | 0.0400 | 71.5394 |
| conditional | 12 | 2 | 0.167 | 0.0450 | 0.0400 | 35.4146 |
| symmetric | 12 | 4 | 0.333 | 0.0000 | 0.0000 | 0.0000 |

## Interpretation

- This resolves the earlier proxy-only blocker at the level of a simulation validation subset: the A1 full URDF is actuated in-loop, and all three lateralization channels are injected into the full-order simulator.
- The result remains `not-hardware-tested`; it should be treated as pre-hardware simulation evidence, not hardware evidence.
