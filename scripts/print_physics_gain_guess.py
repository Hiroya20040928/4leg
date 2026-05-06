#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from controllers import estimate_capture_point_gain  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Print capture-point-based initial gain guesses.")
    parser.add_argument("--mass", type=float, required=True)
    parser.add_argument("--com-height", type=float, required=True)
    parser.add_argument("--safety-scale", type=float, default=1.0)
    parser.add_argument(
        "--controller-params",
        default=str(ROOT / "ros_ws/src/a1_lateral_recovery/config/controller_params.yaml"),
    )
    args = parser.parse_args()

    guess = estimate_capture_point_gain(args.mass, args.com_height, args.safety_scale)
    with Path(args.controller_params).open("r", encoding="utf-8") as f:
        params = yaml.safe_load(f) or {}

    current_kj = float(params.get("kJ", 0.007))
    max_offset = float(params.get("max_lateral_foot_offset", 0.045))
    print(f"omega0: {guess['omega0']:.6f} rad/s")
    print(f"kJ_capture_point_guess: {guess['kJ_capture_point_guess']:.6f} m/Ns")
    print(f"current_kJ: {current_kj:.6f} m/Ns")
    print(
        "recommended_safe_range: "
        f"{guess['recommended_safe_min']:.6f} -- {guess['recommended_safe_max']:.6f} m/Ns"
    )
    print(f"max_lateral_foot_offset: {max_offset:.6f} m")
    if current_kj > 0:
        print(f"current_saturation_impulse: {max_offset / current_kj:.3f} Ns")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
