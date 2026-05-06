#!/usr/bin/env python3
from __future__ import annotations

import argparse
import itertools
from pathlib import Path
from typing import Any, Dict, Iterable, List

import yaml

from a1_boundary.boundary_grid import impulse_range, phase_bins
from a1_experiments.logging_utils import ExperimentLogger
from a1_experiments.trial_config import TrialConfig
from a1_experiments.recovery判定 import RecoveryClassifier

from a1_env import A1PyBulletEnv
from controllers import SafetyMonitor, make_controller


def load_yaml(path: str | Path) -> Dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def load_project_config(config_path: Path) -> tuple[dict, dict, dict, dict]:
    root = config_path.parents[4]
    cfg_dir = root / "ros_ws/src/a1_lateral_recovery/config"
    return (
        load_yaml(config_path),
        load_yaml(cfg_dir / "controller_params.yaml"),
        load_yaml(cfg_dir / "boundary_params.yaml"),
        load_yaml(cfg_dir / "safety_limits.yaml"),
    )


def impulses_from_config(config: MappingLike) -> List[float]:
    if "impulses" in config:
        return [float(v) for v in config["impulses"]]
    return impulse_range(float(config["impulse_start"]), float(config["impulse_stop"]), float(config["impulse_step"]))


MappingLike = Dict[str, Any]


def build_trials(config: MappingLike, label: str) -> Iterable[TrialConfig]:
    phases = phase_bins(int(config["phase_bins"]))
    impulses = impulses_from_config(config)
    speeds = [float(v) for v in config.get("speeds", config.get("speed", [0.6]))]
    frictions = [float(v) for v in config["frictions"]]
    controllers = list(config["controllers"])
    noise_levels = list(config.get("noise_levels", ["none"]))
    repeats = int(config["repeats"])
    pulse_duration = float(config.get("pulse_duration", 0.02))
    trial_index = 0
    for speed, friction, noise, controller, phase, impulse, repeat in itertools.product(
        speeds, frictions, noise_levels, controllers, phases, impulses, range(repeats)
    ):
        seed = 100000 + trial_index * 17 + repeat
        yield TrialConfig(
            trial_id=f"{label}_{trial_index:06d}",
            simulator=str(config.get("simulator", "pybullet")),
            controller_type=controller,
            seed=seed,
            speed=speed,
            friction=friction,
            phase_target=phase,
            impulse_target=impulse,
            pulse_duration=pulse_duration,
            noise_level=noise,
            status_label=label,
        )
        trial_index += 1


def append_blocker(root: Path, message: str) -> None:
    with (root / "BLOCKERS.md").open("a", encoding="utf-8") as f:
        f.write(f"\n## Stage A note\n\n{message}\n")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--label", default="quick", choices=["quick", "full"])
    parser.add_argument("--gui", default="1")
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    root = config_path.parents[4]
    config, controller_params, boundary_params, safety_limits = load_project_config(config_path)
    logger = ExperimentLogger(args.output)
    env = A1PyBulletEnv(gui=str(args.gui).lower() not in {"0", "false", "no"})
    safety_monitor = SafetyMonitor(safety_limits)
    recovery_classifier = RecoveryClassifier(
        roll_limit_rad=float(safety_limits.get("roll_limit_rad", 0.55)),
        pitch_limit_rad=float(safety_limits.get("pitch_limit_rad", 0.55)),
        min_body_height=float(safety_limits.get("min_body_height", 0.16)),
        max_yaw_drift=float(safety_limits.get("max_yaw_drift", 0.65)),
        max_lateral_deviation=float(safety_limits.get("max_lateral_deviation", 0.75)),
        recovery_window=float(config.get("recovery_window", 3.0)),
    )

    try:
        for trial in build_trials(config, args.label):
            controller = make_controller(trial.controller_type, controller_params, boundary_params)
            result = env.run_trial(trial, controller, safety_monitor, recovery_classifier)
            logger.append(result.as_dict())
        logger.flush()
    finally:
        env.close()

    if env.status.simulator_label != "pybullet_a1_urdf":
        append_blocker(
            root,
            f"- `{args.label}` Stage A used `{env.status.simulator_label}`. {env.status.note}. Results are pipeline verification and not A1 full-order evidence.\n",
        )
    if env.status.gui_requested and not env.status.gui_used:
        append_blocker(root, "- GUI was requested for Stage A but could not be used; run with a working X/Wayland session to visually inspect simulation.\n")
    print(f"[stage-a-{args.label}] wrote {len(logger.records)} trials to {args.output}")
    print(f"[stage-a-{args.label}] simulator={env.status.simulator_label}; gui_used={env.status.gui_used}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

