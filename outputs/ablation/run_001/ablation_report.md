# Ablation Study Report

This is a reduced-order/proxy ablation for screening and trend analysis. It is not full-order or hardware evidence.

- git_commit: `unknown`
- command: `scripts/run_ablation_study.py --phase-bins 8 --impulse-values 0,1,2,3,4,5,6 --seeds 0,1,2 --output-dir outputs/ablation/run_001`
- trials: `2016`
- best recovery-rate controller: `optimized_conditional`
- best recovery_rate: `1.000`
- best cost_score_mean: `0.903`

The summary table includes bootstrap 95% confidence intervals, Cohen's d for lateral deviation, and Cliff's delta for cost score against `conditional_all_channels`. These are descriptive statistics; do not overclaim p-value-level significance from this proxy run.
