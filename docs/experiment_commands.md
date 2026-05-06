# Experiment Commands

Run from the repository root:

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1
```

This workspace uses `python3`. If your environment provides `python`, the commands are otherwise identical.

## Tests

```bash
bash scripts/run_tests.sh
```

or:

```bash
PYTHONPATH="$PWD/python:$PWD/sim_pybullet" pytest -q python/tests
```

## Physics Gain Guess

```bash
python3 scripts/print_physics_gain_guess.py --mass 13.741 --com-height 0.285
```

This prints the capture-point-based initial guess for `kJ`. It is a physical initial value, not proof of final optimality.

## Small PyBullet Full-Order Check

```bash
python3 scripts/run_full_order_grid.py \
  --controllers symmetric conditional_all_channels \
  --phase-bins 4 \
  --impulse-values 0,2,4 \
  --seeds 0 \
  --speed 0.35 \
  --friction 0.8 \
  --gui \
  --output-dir outputs/smoke_full_order
```

If `DISPLAY` is unavailable, the script warns and falls back to PyBullet DIRECT/headless.

To run the same check headless:

```bash
python3 scripts/run_full_order_grid.py \
  --controllers symmetric conditional_all_channels \
  --phase-bins 4 \
  --impulse-values 0,2,4 \
  --seeds 0 \
  --speed 0.35 \
  --friction 0.8 \
  --no-gui \
  --output-dir outputs/smoke_full_order
```

## Ablation Study

```bash
python3 scripts/run_ablation_study.py \
  --phase-bins 8 \
  --impulse-values 0,1,2,3,4,5,6 \
  --seeds 0,1,2 \
  --output-dir outputs/ablation/run_001
```

This is a reduced-order/proxy ablation. It is useful for screening channel effects, but full-order PyBullet re-evaluation is required for physical claims.

## Recovery Boundary Map

```bash
python3 scripts/run_recovery_boundary_map.py \
  --controllers symmetric always_asymmetric conditional_all_channels optimized_conditional learned_alpha_conditional \
  --phase-bins 16 \
  --impulse-values 0,1,2,3,4,5,6,7,8 \
  --speeds 0.25,0.35,0.50 \
  --frictions 0.5,0.8,1.0 \
  --seeds 0,1,2 \
  --output-dir outputs/reduced_order_proxy_boundary_map/run_001
```

The output includes `recovery_boundary.csv`, `controller_summary.csv`, controller heatmaps, delta recovery maps, `alpha_activation_map.png`, and `failure_reason_map.png`.

## Parameter Optimization

```bash
python3 scripts/optimize_lateralization_params.py \
  --method random \
  --trials 50 \
  --output-dir outputs/param_optimization/random_001
```

`--method optuna` and `--method cmaes` are accepted but currently fall back to dependency-free random search unless those backends are implemented. The saved `best_params.yaml` must be re-evaluated in full-order PyBullet.

## Optimized Full-Order Evaluation

```bash
python3 scripts/run_full_order_grid.py \
  --controllers symmetric conditional_all_channels optimized_conditional always_asymmetric \
  --controller-params outputs/param_optimization/random_001/best_params.yaml \
  --phase-bins 16 \
  --impulse-values 0,1,2,3,4,5,6,7,8 \
  --seeds 0,1,2,3,4 \
  --output-dir outputs/full_order_grid/optimized_eval_001
```

## Optional Video Recording

```bash
python3 scripts/run_full_order_grid.py \
  --controllers conditional_all_channels \
  --phase-values 0.75 \
  --impulse-values 4 \
  --seeds 0 \
  --speed 0.35 \
  --friction 0.8 \
  --record-video \
  --record-every-n 8 \
  --output-dir outputs/full_order_grid/video_case
```

Videos are saved under `outputs/full_order_grid/video_case/videos/` when OpenCV is available.

## Control-Flow Explanation PDFs

```bash
python3 scripts/generate_control_flow_pdfs.py
```

This generates two-column appendix PDFs under `docs/control_flow_pdfs/`.
The left column contains the original syntax-highlighted Python source, and the
right column explains the processing flow, equations, and dependencies for each
major control program.

## Optional RL Alpha Scaffold

The RL alpha path is optional and must not be described as trained until model and evaluation artifacts exist.

```bash
python3 scripts/train_alpha_policy.py \
  --timesteps 200000 \
  --output-dir outputs/rl_alpha/run_001
```

```bash
python3 scripts/evaluate_alpha_policy.py \
  --policy outputs/rl_alpha/run_001/best_model.json \
  --output-dir outputs/rl_alpha/eval_001
```

## Long-Horizon Qualified Proxy

```bash
bash scripts/run_qualified_long_horizon_all.sh
```

This is a batch proxy command, not a GUI command. It is useful for long-distance qualification and broad parameter sweeps, but it must remain separated from full-order PyBullet evidence.
