# Ablation Study Report

This is a reduced-order/proxy ablation for screening and trend analysis. It is not full-order or hardware evidence.

- git_commit: `unknown`
- command: `scripts/run_ablation_study.py --controllers symmetric conditional_all_channels conditional_foot_only --phase-bins 2 --impulse-values 0,2 --seeds 0 --output-dir outputs/smoke_ablation`
- trials: `12`
- best recovery-rate controller: `symmetric`
- best recovery_rate: `1.000`
- best cost_score_mean: `0.490`

The summary table includes bootstrap 95% confidence intervals, Cohen's d for lateral deviation, and Cliff's delta for cost score against `conditional_all_channels`. These are descriptive statistics; do not overclaim p-value-level significance from this proxy run.
