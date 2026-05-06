# Representative full-order cases

These commands replay single PyBullet cases. Results are simulation-only and do not imply hardware validation.

## all controllers recovered

- controller: `symmetric`
- phase: `0.000`
- impulse: `0.000` Ns
- seed: `0`
- status: `recovered`

```bash
python scripts/run_full_order_grid.py --controllers symmetric --phase-values 0.000000 --impulse-values 0.000000 --seeds 0 --speed 0.350000 --friction 0.800000 --gui --output-dir outputs/full_order_grid/replay_case
```
