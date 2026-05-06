# 10 Safety Protocol Dry Run

Simulation trials use the same safety status schema expected for hardware planning.

Safety monitors check:

- roll angle limit
- pitch angle limit
- body height lower limit
- excessive yaw drift
- excessive lateral deviation
- joint limit
- joint velocity limit
- torque or effort limit when available
- friction cone violation when GRF is available
- NaN command
- contact loss
- simulation explosion
- timeout
- self-collision when available
- swing clearance violation
- cross-leg collision risk

On violation:

```text
trial_status = failed_safety
failure_reason = specific reason
```

Safety failures must never be counted as recovered.

