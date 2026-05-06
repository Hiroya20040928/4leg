#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

from full_order_a1 import A1FullOrderPyBullet, FullOrderTrial, default_configs, write_rows


def build_trials() -> list[FullOrderTrial]:
    controllers = ["symmetric", "always_asymmetric", "conditional"]
    phases = [0.0, 0.25, 0.5, 0.75]
    impulses = [0.0, 2.0, 4.0]
    trials: list[FullOrderTrial] = []
    idx = 0
    for controller in controllers:
        for phase in phases:
            for impulse in impulses:
                trials.append(
                    FullOrderTrial(
                        trial_id=f"full_order_{idx:04d}",
                        controller_type=controller,
                        seed=300000 + idx,
                        phase_target=phase,
                        impulse_target=impulse,
                    )
                )
                idx += 1
    return trials


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="results/stage_a_full_order_validation")
    parser.add_argument("--gui", default="1")
    args = parser.parse_args()

    gui = str(args.gui).lower() not in {"0", "false", "no"}
    controller_params, boundary_params = default_configs()
    sim = A1FullOrderPyBullet(gui=gui)
    rows = []
    try:
        for trial in build_trials():
            row = sim.run_trial(trial, controller_params, boundary_params)
            rows.append(row)
            print(
                "[full-order] {trial_id} {controller_type} phase={phase_target:.2f} "
                "J={impulse_target:.1f} status={trial_status} alpha={alpha_time_series_summary}".format(**row),
                flush=True,
            )
    finally:
        sim.close()

    out = Path(args.output)
    write_rows(out, rows)
    print(f"[full-order] wrote {len(rows)} trials to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
