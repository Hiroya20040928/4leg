from __future__ import annotations

import importlib.util
import math
import subprocess
import sys
from pathlib import Path

import yaml

from controllers import HybridStanceSwingMapper, LateralizationPolicy, estimate_capture_point_gain, make_controller


ROOT = Path(__file__).resolve().parents[2]


def base_params() -> dict:
    return {
        "kJ": 0.007,
        "kv": 0.015,
        "kphi": 0.03,
        "kw": 0.01,
        "cv": 0.015,
        "cw": 0.008,
        "lphi": 0.6,
        "lw": 0.08,
        "max_lateral_foot_offset": 0.045,
        "max_touchdown_advance": 0.04,
        "max_grf_bias": 0.18,
        "enable_foot_offset_channel": True,
        "enable_touchdown_advance_channel": True,
        "enable_load_bias_channel": True,
        "enable_lateral_force_channel": True,
    }


def boundary_params() -> dict:
    return {"jmax_default": 5.0, "eps_model_default": 0.7, "delta_on": 0.6, "delta_off": 0.84, "alpha_smoothing": 0.15}


def test_lateralization_zero_impulse_outputs_zero() -> None:
    cmds = LateralizationPolicy(base_params()).group_commands(0.0, 0.2, 0.1, 0.1)
    for group in ("L", "R"):
        assert cmds[group] == {"foot_offset": 0.0, "touchdown_advance": 0.0, "lambda_z": 0.0, "f_y": 0.0}


def test_lateralization_sign_flip_and_saturation() -> None:
    policy = LateralizationPolicy(base_params())
    pos = policy.group_commands(100.0, 5.0, 2.0, 2.0)
    neg = policy.group_commands(-100.0, 5.0, 2.0, 2.0)
    assert pos["L"]["foot_offset"] == -neg["L"]["foot_offset"]
    assert pos["R"]["touchdown_advance"] == -neg["R"]["touchdown_advance"]
    assert math.isclose(pos["L"]["lambda_z"] + pos["R"]["lambda_z"], 0.0, abs_tol=1e-12)
    assert abs(pos["L"]["foot_offset"]) <= base_params()["max_lateral_foot_offset"]
    assert abs(pos["L"]["touchdown_advance"]) <= base_params()["max_touchdown_advance"]
    assert abs(pos["L"]["lambda_z"]) <= base_params()["max_grf_bias"]


def test_lateralization_channel_disable() -> None:
    params = base_params()
    params.update(
        {
            "enable_foot_offset_channel": False,
            "enable_touchdown_advance_channel": False,
            "enable_load_bias_channel": False,
            "enable_lateral_force_channel": False,
        }
    )
    cmds = LateralizationPolicy(params).group_commands(3.0, 0.2, 0.1, 0.1)
    for group in ("L", "R"):
        assert all(value == 0.0 for value in cmds[group].values())


def test_capture_point_gain_estimator() -> None:
    result = estimate_capture_point_gain(13.741, 0.285)
    assert result["omega0"] > 0.0
    assert result["recommended_safe_min"] < result["kJ_capture_point_guess"] < result["recommended_safe_max"]


def test_mapper_contact_modes_and_alpha_scaling() -> None:
    mapper = HybridStanceSwingMapper()
    assert mapper.contact_mode(0.25)["stance"] == ["FL", "RR"]
    assert mapper.contact_mode(0.75)["stance"] == ["FR", "RL"]
    group_commands = {
        "L": {"foot_offset": 0.03, "touchdown_advance": -0.01, "lambda_z": 0.10, "f_y": 0.02},
        "R": {"foot_offset": -0.03, "touchdown_advance": 0.01, "lambda_z": -0.10, "f_y": -0.02},
    }
    zero, _ = mapper.map_commands(0.25, group_commands, alpha=0.0)
    assert all(all(value == 0.0 for value in leg.values()) for leg in zero.values())
    one, _ = mapper.map_commands(0.25, group_commands, alpha=1.0)
    assert one["FL"]["lambda_z_bias"] == 0.10
    assert one["RR"]["f_y_bias"] == -0.02
    assert one["FR"]["foot_offset_y"] == -0.03
    assert one["RL"]["touchdown_advance"] == -0.01


def test_make_controller_ablation_names_and_unknown_error() -> None:
    for name in [
        "symmetric",
        "always_asymmetric",
        "conditional",
        "conditional_foot_only",
        "conditional_touchdown_only",
        "conditional_load_only",
        "conditional_lateral_force_only",
        "conditional_no_foot",
        "conditional_no_touchdown",
        "conditional_no_load",
        "conditional_no_lateral_force",
        "conditional_all_channels",
        "optimized_conditional",
        "learned_alpha_conditional",
    ]:
        make_controller(name, base_params(), boundary_params())
    try:
        make_controller("does_not_exist", base_params(), boundary_params())
    except ValueError as exc:
        assert "unknown controller_type" in str(exc)
    else:
        raise AssertionError("unknown controller_type should raise")


def load_script_module(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_optimization_random_search_smoke(tmp_path: Path) -> None:
    script = ROOT / "scripts/optimize_lateralization_params.py"
    result = subprocess.run(
        [sys.executable, str(script), "--method", "random", "--trials", "1", "--output-dir", str(tmp_path)],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=True,
    )
    assert "best score" in result.stdout
    best = yaml.safe_load((tmp_path / "best_params.yaml").read_text(encoding="utf-8"))
    assert best["boundary_params"]["delta_off"] > best["boundary_params"]["delta_on"]
    assert (tmp_path / "trials.csv").exists()


def test_boundary_map_smoke_outputs(tmp_path: Path) -> None:
    script = ROOT / "scripts/run_recovery_boundary_map.py"
    subprocess.run(
        [
            sys.executable,
            str(script),
            "--controllers",
            "symmetric",
            "conditional_all_channels",
            "--phase-bins",
            "2",
            "--impulse-values",
            "0,2",
            "--speeds",
            "0.35",
            "--frictions",
            "0.8",
            "--seeds",
            "0",
            "--output-dir",
            str(tmp_path),
        ],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=True,
    )
    assert (tmp_path / "recovery_boundary.csv").exists()
    assert (tmp_path / "controller_summary.csv").exists()
    assert (tmp_path / "phase_impulse_heatmap_conditional_all_channels.png").exists()
    assert (tmp_path / "alpha_activation_map.png").exists()
    assert (tmp_path / "failure_reason_map.png").exists()


def test_alpha_env_reset_step_and_clip() -> None:
    sys.path.insert(0, str(ROOT))
    from envs.lateralization_alpha_env import LateralizationAlphaEnv

    env = LateralizationAlphaEnv(seed=1)
    obs, info = env.reset(seed=2)
    assert obs.shape == (11,)
    assert info["note"] == "reduced_order_alpha_scaffold"
    _obs, reward, terminated, truncated, step_info = env.step([2.5])
    assert terminated is True
    assert truncated is False
    assert isinstance(reward, float)
    assert step_info["alpha"] == 1.0
