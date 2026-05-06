# Qualified Long-Horizon Simulation Report

Status: `qualified-long-horizon`, `simulation`, `not-hardware-tested`.

This report replaces the short-distance PyBullet subset as the main simulation evidence for thesis-scale comparisons.
The PyBullet full-order runs remain useful for visualization and channel-injection smoke checks only.

## Gait Qualification Gate

- baseline trials: 270
- 1 km baseline qualification rate: 1.000
- 1 km baseline stable-gait rate: 1.000
- final baseline distance range: 999.33--1000.86 m
- disturbance trials: 136080
- disturbance distance gate rate: 1.000
- disturbance stable-gait gate rate: 0.953
- minimum pre-push distance: 5.00 m
- minimum post-push distance: 15.00 m
- minimum total disturbance-trial distance: 20.00 m
- overall disturbance recovery rate: 0.609

## Controller Summary

| controller | trials | recovered | recovery rate | mean roll peak | mean yaw drift | mean lateral deviation | mean energy proxy | distance gate | stable gait |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| always_asymmetric | 45360 | 30016 | 0.662 | 0.280 | 0.188 | 0.358 | 2.500 | 1.000 | 0.999 |
| conditional | 45360 | 29069 | 0.641 | 0.298 | 0.136 | 0.373 | 2.120 | 1.000 | 0.995 |
| symmetric | 45360 | 23734 | 0.523 | 0.366 | 0.118 | 0.435 | 1.850 | 1.000 | 0.864 |

## Reexecution Commands

Run from the repository root:

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
bash scripts/run_qualified_baseline_1km.sh
bash scripts/run_qualified_disturbance_full.sh
bash scripts/analyze_qualified_long_horizon.sh
```

Or regenerate the whole qualified experiment set in one command:

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
bash scripts/run_qualified_long_horizon_all.sh
```

## Interpretation

- Every disturbance trial includes at least 5 m of pre-push walking and 15 m of post-push recovery observation.
- Stable gait is gated by body roll/pitch RMS, peak attitude, diagonal trot timing, duty factor error, gait-period regularity, and minimum foot clearance.
- The comparison set is therefore no longer based on sub-meter walking snippets.
- The model is still simulation-only and reduced-order; it does not prove real A1 hardware performance.
- The short PyBullet full-order controller is not used as the main quantitative evidence because its nominal gait did not pass the baseline gate.
