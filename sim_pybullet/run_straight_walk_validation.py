#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from full_order_a1 import A1FullOrderPyBullet, FullOrderTrial, default_configs, write_rows


def str_to_bool(value: str) -> bool:
    return str(value).lower() not in {"0", "false", "no", "off"}


def main() -> int:
    parser = argparse.ArgumentParser(description="Run a no-disturbance straight-walk validation trial.")
    parser.add_argument("--output", default="results/straight_walk_validation")
    parser.add_argument("--distance", type=float, default=1000.0, help="Target forward distance in meters.")
    parser.add_argument("--speed", type=float, default=1.0, help="Commanded gait speed in m/s.")
    parser.add_argument("--controller", default="symmetric", choices=["symmetric", "always_asymmetric", "conditional"])
    parser.add_argument("--phase", type=float, default=0.0)
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--gui", default="0")
    parser.add_argument("--realtime", action="store_true")
    parser.add_argument("--max-lateral-drift", type=float, default=1.0)
    parser.add_argument("--max-yaw", type=float, default=0.35)
    parser.add_argument("--distance-tolerance", type=float, default=0.98)
    parser.add_argument("--progress-every-s", type=float, default=20.0)
    args = parser.parse_args()

    if args.distance <= 0:
        raise ValueError("--distance must be positive")
    if args.speed <= 0:
        raise ValueError("--speed must be positive")

    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    controller_params, boundary_params = default_configs()
    sim = A1FullOrderPyBullet(gui=str_to_bool(args.gui))
    duration = float(args.distance) / float(args.speed)
    expected_steps = int(duration / sim.timestep)
    print(
        f"[straight-walk] target={args.distance:.1f} m speed={args.speed:.2f} m/s "
        f"duration={duration:.1f} s steps~{expected_steps}"
    )

    next_progress_step = 0
    progress_interval = max(1, int(float(args.progress_every_s) / sim.timestep))

    def progress(env: A1FullOrderPyBullet, step: int, t: float, state: dict) -> None:
        nonlocal next_progress_step
        if step < next_progress_step:
            return
        next_progress_step = step + progress_interval
        pos = state["pos"]
        print(
            f"[straight-walk] sim_t={t:.1f}s x={float(pos[0]):.3f}m "
            f"y={float(pos[1]):.3f}m roll={float(state['roll']):.3f} yaw={float(state['yaw']):.3f}",
            flush=True,
        )

    trial = FullOrderTrial(
        trial_id=f"straight_{int(args.distance)}m_{args.controller}",
        controller_type=args.controller,
        seed=600001,
        phase_target=float(args.phase) % 1.0,
        impulse_target=0.0,
        speed=float(args.speed),
        friction=float(args.friction),
        duration=duration,
        push_time=duration + 1.0,
    )

    try:
        row = sim.run_trial(
            trial,
            controller_params,
            boundary_params,
            frame_callback=progress,
            realtime=bool(args.realtime),
        )
    finally:
        sim.close()

    final_x = float(row["final_x"])
    final_y = float(row["final_y"])
    yaw = float(row["yaw_drift_max"])
    lateral = float(row["lateral_deviation_max"])
    safety_pass = row["safety_status"] == "ok"
    distance_pass = final_x >= float(args.distance) * float(args.distance_tolerance)
    straight_pass = abs(final_y) <= float(args.max_lateral_drift) and lateral <= float(args.max_lateral_drift) and yaw <= float(args.max_yaw)
    validation_pass = bool(safety_pass and distance_pass and straight_pass)

    row.update(
        {
            "validation_type": "straight_walk_no_disturbance",
            "target_distance_m": float(args.distance),
            "target_duration_s": duration,
            "distance_tolerance": float(args.distance_tolerance),
            "max_lateral_drift_allowed_m": float(args.max_lateral_drift),
            "max_yaw_allowed_rad": float(args.max_yaw),
            "safety_pass": safety_pass,
            "distance_pass": distance_pass,
            "straight_pass": straight_pass,
            "validation_pass": validation_pass,
        }
    )
    write_rows(output, [row])
    summary_path = output / "summary.json"
    summary_path.write_text(json.dumps(row, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(
        "[straight-walk] validation_pass={validation_pass}; safety={safety_status}; "
        "failure={failure_reason}; final_x={final_x:.3f}; final_y={final_y:.3f}; "
        "yaw_max={yaw_drift_max:.3f}".format(**row)
    )
    print(f"[straight-walk] wrote {output / 'trials.csv'}")
    return 0 if validation_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
