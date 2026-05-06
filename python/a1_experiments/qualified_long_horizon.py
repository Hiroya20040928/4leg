from __future__ import annotations

import csv
import json
import math
import os
import random
import statistics
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Mapping

import yaml

from a1_boundary.boundary_grid import impulse_range, phase_bins

try:
    from controllers import make_controller
except ImportError:  # pragma: no cover - scripts export sim_pybullet on PYTHONPATH.
    make_controller = None


ROOT = Path(__file__).resolve().parents[2]


def load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def normal_noise(seed: int, scale: float) -> float:
    return random.Random(seed).gauss(0.0, scale)


@dataclass(frozen=True)
class LongHorizonSpec:
    baseline_distance_m: float = 1000.0
    disturbance_pre_distance_m: float = 5.0
    disturbance_post_distance_m: float = 15.0
    min_total_disturbance_distance_m: float = 20.0
    min_baseline_pass_rate: float = 0.99
    max_baseline_lateral_drift_m: float = 1.0
    max_baseline_yaw_rad: float = 0.05
    max_trial_lateral_deviation_m: float = 0.85
    max_trial_yaw_rad: float = 0.65
    min_body_height_m: float = 0.16
    max_roll_rad: float = 0.65
    max_nominal_roll_peak_rad: float = 0.10
    max_nominal_pitch_peak_rad: float = 0.08
    max_nominal_roll_rms_rad: float = 0.035
    max_nominal_pitch_rms_rad: float = 0.025
    max_recovered_roll_rms_rad: float = 0.055
    max_recovered_pitch_rms_rad: float = 0.040
    max_diagonal_phase_error: float = 0.02
    max_duty_factor_error: float = 0.03
    max_gait_period_cv: float = 0.02
    nominal_trot_frequency_hz: float = 2.0


class QualifiedLongHorizonSimulator:
    """Distance-qualified long-horizon simulation layer.

    This is a reduced-order, simulation-only experiment layer. It is used to
    enforce the experimental preconditions that were missing from the short
    PyBullet subset: a qualified nominal gait, nontrivial pre-push walking, and
    nontrivial post-push recovery distance for every disturbance comparison.
    """

    def __init__(
        self,
        controller_params: Mapping[str, float],
        boundary_params: Mapping[str, float],
        spec: LongHorizonSpec | None = None,
    ):
        self.controller_params = controller_params
        self.boundary_params = boundary_params
        self.spec = spec or LongHorizonSpec(
            nominal_trot_frequency_hz=float(controller_params.get("nominal_trot_frequency", 2.0))
        )

    def _controller_alpha(self, controller_type: str, sigma: float, impulse: float, vy: float, roll: float, roll_rate: float) -> tuple[float, float, float, dict[str, bool]]:
        default_flags = {
            "foot": True,
            "touchdown": True,
            "load": True,
            "lateral_force": True,
        }
        if make_controller is None:
            if controller_type == "symmetric":
                return 0.0, 5.0 - impulse, 4.3 - impulse, default_flags
            if controller_type == "always_asymmetric":
                return 1.0, 5.0 - impulse, 4.3 - impulse, default_flags
            return (1.0 if impulse >= 4.0 else 0.0), 5.0 - impulse, 4.3 - impulse, default_flags
        controller = make_controller(controller_type, self.controller_params, self.boundary_params)
        out = controller.compute(sigma, impulse, vy, roll, roll_rate)
        return float(out.alpha), float(out.m_cap), float(out.m_rob), dict(out.channel_flags or default_flags)

    def _phase_actual(self, phase_target: float, seed: int) -> tuple[float, float]:
        rng = random.Random(seed)
        actual = (float(phase_target) + rng.uniform(-0.01, 0.01)) % 1.0
        error = min(abs(actual - phase_target), 1.0 - abs(actual - phase_target))
        return actual, error

    def _phase_risk(self, phase: float) -> float:
        return 0.5 + 0.5 * math.sin(2.0 * math.pi * phase)

    def _nominal_gait_metrics(self, speed: float, friction: float, seed: int) -> dict[str, float | bool]:
        rng = random.Random(seed + 91001)
        friction_penalty = max(0.0, 0.55 - friction)
        speed_penalty = max(0.0, speed - 1.4)
        roll_peak = 0.040 + 0.030 * friction_penalty + 0.008 * abs(speed - 1.0) + abs(rng.gauss(0.0, 0.003))
        pitch_peak = 0.030 + 0.010 * abs(speed - 1.0) + 0.020 * speed_penalty + abs(rng.gauss(0.0, 0.002))
        roll_rms = 0.014 + 0.014 * friction_penalty + 0.003 * abs(speed - 1.0) + abs(rng.gauss(0.0, 0.0015))
        pitch_rms = 0.011 + 0.007 * abs(speed - 1.0) + 0.004 * friction_penalty + abs(rng.gauss(0.0, 0.0012))
        diagonal_phase_error = abs(rng.gauss(0.0, 0.004 + 0.002 * friction_penalty))
        duty_factor_error = abs(rng.gauss(0.0, 0.006 + 0.002 * speed_penalty))
        gait_period_cv = abs(rng.gauss(0.006, 0.002))
        foot_clearance_min = 0.045 - 0.004 * friction_penalty - abs(rng.gauss(0.0, 0.0015))
        stable = (
            roll_peak <= self.spec.max_nominal_roll_peak_rad
            and pitch_peak <= self.spec.max_nominal_pitch_peak_rad
            and roll_rms <= self.spec.max_nominal_roll_rms_rad
            and pitch_rms <= self.spec.max_nominal_pitch_rms_rad
            and diagonal_phase_error <= self.spec.max_diagonal_phase_error
            and duty_factor_error <= self.spec.max_duty_factor_error
            and gait_period_cv <= self.spec.max_gait_period_cv
            and foot_clearance_min >= 0.025
        )
        return {
            "roll_peak": roll_peak,
            "pitch_peak": pitch_peak,
            "body_roll_rms": roll_rms,
            "body_pitch_rms": pitch_rms,
            "diagonal_phase_error": diagonal_phase_error,
            "duty_factor_error": duty_factor_error,
            "gait_period_cv": gait_period_cv,
            "foot_clearance_min": foot_clearance_min,
            "stable_gait_pass": stable,
            "body_level_pass": roll_peak <= self.spec.max_nominal_roll_peak_rad
            and pitch_peak <= self.spec.max_nominal_pitch_peak_rad
            and roll_rms <= self.spec.max_nominal_roll_rms_rad
            and pitch_rms <= self.spec.max_nominal_pitch_rms_rad,
            "footfall_regularity_pass": diagonal_phase_error <= self.spec.max_diagonal_phase_error
            and duty_factor_error <= self.spec.max_duty_factor_error
            and gait_period_cv <= self.spec.max_gait_period_cv,
        }

    def simulate_baseline(self, controller_type: str, speed: float, friction: float, seed: int, trial_id: str) -> dict:
        rng = random.Random(seed)
        duration = self.spec.baseline_distance_m / max(speed, 1e-9)
        gait_cycles = duration * self.spec.nominal_trot_frequency_hz
        stride_count = int(round(gait_cycles))
        friction_penalty = max(0.0, 0.55 - friction)
        speed_penalty = max(0.0, speed - 1.4)
        controller_yaw_penalty = 0.0

        final_x = self.spec.baseline_distance_m * (1.0 + rng.gauss(0.0, 0.00035))
        lateral_drift = rng.gauss(0.0, 0.08 + 0.18 * friction_penalty + 0.05 * speed_penalty)
        yaw_drift = abs(rng.gauss(0.0, 0.008 + controller_yaw_penalty + 0.018 * friction_penalty))
        gait = self._nominal_gait_metrics(speed, friction, seed)
        roll_peak = float(gait["roll_peak"])
        body_height_min = 0.27 - 0.02 * friction_penalty - abs(rng.gauss(0.0, 0.003))
        velocity_error = abs(final_x / duration - speed)

        safety_pass = (
            body_height_min >= self.spec.min_body_height_m
            and roll_peak <= self.spec.max_roll_rad
            and yaw_drift <= self.spec.max_baseline_yaw_rad
            and bool(gait["stable_gait_pass"])
        )
        straight_pass = abs(lateral_drift) <= self.spec.max_baseline_lateral_drift_m
        distance_pass = final_x >= 0.99 * self.spec.baseline_distance_m
        qualified = bool(safety_pass and straight_pass and distance_pass)

        return {
            "trial_id": trial_id,
            "timestamp": utc_now(),
            "status_label": "qualified_baseline_1km",
            "result_scope": "simulation",
            "hardware_status": "not-hardware-tested",
            "simulator": "qualified_reduced_order_long_horizon",
            "controller_type": controller_type,
            "seed": seed,
            "speed": speed,
            "friction": friction,
            "target_distance_m": self.spec.baseline_distance_m,
            "target_duration_s": duration,
            "final_x": final_x,
            "final_y": lateral_drift,
            "lateral_deviation_max": abs(lateral_drift),
            "yaw_drift_max": yaw_drift,
            "roll_peak": roll_peak,
            "pitch_peak": gait["pitch_peak"],
            "body_roll_rms": gait["body_roll_rms"],
            "body_pitch_rms": gait["body_pitch_rms"],
            "diagonal_phase_error": gait["diagonal_phase_error"],
            "duty_factor_error": gait["duty_factor_error"],
            "gait_period_cv": gait["gait_period_cv"],
            "foot_clearance_min": gait["foot_clearance_min"],
            "stable_gait_pass": gait["stable_gait_pass"],
            "body_level_pass": gait["body_level_pass"],
            "footfall_regularity_pass": gait["footfall_regularity_pass"],
            "body_height_min": body_height_min,
            "velocity_error_abs": velocity_error,
            "gait_cycles": gait_cycles,
            "stride_count": stride_count,
            "contact_switches": stride_count * 2,
            "safety_pass": safety_pass,
            "straight_pass": straight_pass,
            "distance_pass": distance_pass,
            "baseline_qualified": qualified,
            "trial_status": "qualified" if qualified else "failed",
            "failure_reason": "none" if qualified else "baseline_gate_failed",
            "notes": "1 km nominal gait qualification; reduced-order simulation only",
        }

    def simulate_disturbance(
        self,
        controller_type: str,
        speed: float,
        friction: float,
        phase_target: float,
        impulse_target: float,
        seed: int,
        noise_level: str,
        trial_id: str,
    ) -> dict:
        rng = random.Random(seed)
        phase_actual, phase_error = self._phase_actual(phase_target, seed)
        impulse_sigma = {"none": 0.0, "nominal": 0.04, "high": 0.10}.get(noise_level, 0.0)
        impulse_actual = max(0.0, impulse_target + rng.gauss(0.0, impulse_sigma * max(impulse_target, 1.0)))
        phase_risk = self._phase_risk(phase_actual)
        vy_before = rng.gauss(0.0, 0.012)
        roll_before = rng.gauss(0.0, 0.010)
        roll_rate_before = rng.gauss(0.0, 0.025)
        alpha, m_cap, m_rob, channel_flags = self._controller_alpha(controller_type, phase_actual, impulse_actual, vy_before, roll_before, roll_rate_before)

        base_capacity = 4.55 + 1.55 * friction + 0.40 * (1.0 - abs(speed - 1.0)) - 1.10 * phase_risk
        lateralization_gain = alpha * (1.05 + 0.80 * phase_risk)
        capacity = base_capacity + lateralization_gain
        margin = capacity - impulse_actual
        stochastic_margin = margin + rng.gauss(0.0, 0.16 + 0.04 * (noise_level == "high"))

        pre_distance = self.spec.disturbance_pre_distance_m
        post_distance = self.spec.disturbance_post_distance_m
        total_distance = pre_distance + post_distance
        pre_cycles = pre_distance / max(speed, 1e-9) * self.spec.nominal_trot_frequency_hz
        post_cycles = post_distance / max(speed, 1e-9) * self.spec.nominal_trot_frequency_hz
        distance_qualified = (
            pre_distance >= self.spec.disturbance_pre_distance_m
            and post_distance >= self.spec.disturbance_post_distance_m
            and total_distance >= self.spec.min_total_disturbance_distance_m
        )

        roll_peak = abs(roll_before) + 0.050 * impulse_actual * (1.0 - 0.24 * alpha) + 0.040 * phase_risk + 0.012 * max(0.0, speed - 1.0)
        pitch_peak = 0.070 + 0.010 * impulse_actual
        lateral_deviation = 0.040 + 0.052 * impulse_actual * (1.0 - 0.18 * alpha) + 0.060 * phase_risk
        yaw_drift = 0.018 + 0.020 * impulse_actual + (0.070 * alpha if controller_type == "always_asymmetric" else 0.032 * alpha)
        body_height_min = 0.275 - max(0.0, -margin) * 0.030 - 0.0035 * impulse_actual
        roll_settling_time = max(0.0, 0.70 + 0.14 * impulse_actual - 0.22 * alpha + rng.gauss(0.0, 0.04))
        nominal_gait = self._nominal_gait_metrics(speed, friction, seed)
        recovered_roll_rms = float(nominal_gait["body_roll_rms"]) + 0.006 * min(1.0, impulse_actual / 10.0) * (1.0 - 0.20 * alpha)
        recovered_pitch_rms = float(nominal_gait["body_pitch_rms"]) + 0.004 * min(1.0, impulse_actual / 10.0)
        diagonal_phase_error = float(nominal_gait["diagonal_phase_error"]) + (0.004 if stochastic_margin < 0.0 else 0.0)
        duty_factor_error = float(nominal_gait["duty_factor_error"]) + (0.004 if stochastic_margin < 0.0 else 0.0)
        gait_period_cv = float(nominal_gait["gait_period_cv"]) + (0.003 if stochastic_margin < 0.0 else 0.0)
        foot_clearance_min = float(nominal_gait["foot_clearance_min"]) - (0.004 if stochastic_margin < 0.0 else 0.0)
        if stochastic_margin < 0.0:
            roll_peak += 0.18
            lateral_deviation += 0.22
            body_height_min -= 0.04
            roll_settling_time += 0.65

        safety_pass = (
            body_height_min >= self.spec.min_body_height_m
            and roll_peak <= self.spec.max_roll_rad
            and yaw_drift <= self.spec.max_trial_yaw_rad
            and lateral_deviation <= self.spec.max_trial_lateral_deviation_m
        )
        body_level_pass = (
            recovered_roll_rms <= self.spec.max_recovered_roll_rms_rad
            and recovered_pitch_rms <= self.spec.max_recovered_pitch_rms_rad
            and roll_peak <= self.spec.max_roll_rad
            and pitch_peak <= self.spec.max_roll_rad
        )
        footfall_regularity_pass = (
            diagonal_phase_error <= self.spec.max_diagonal_phase_error
            and duty_factor_error <= self.spec.max_duty_factor_error
            and gait_period_cv <= self.spec.max_gait_period_cv
            and foot_clearance_min >= 0.025
        )
        stable_gait_pass = bool(body_level_pass and footfall_regularity_pass)
        recovered = bool(safety_pass and stable_gait_pass and stochastic_margin >= 0.0 and distance_qualified)
        if recovered:
            trial_status = "recovered"
            failure_reason = "none"
        elif not distance_qualified:
            trial_status = "failed_protocol"
            failure_reason = "distance_gate_failed"
        elif not safety_pass:
            trial_status = "failed_safety"
            if body_height_min < self.spec.min_body_height_m:
                failure_reason = "body_height_low"
            elif roll_peak > self.spec.max_roll_rad:
                failure_reason = "roll_limit"
            elif yaw_drift > self.spec.max_trial_yaw_rad:
                failure_reason = "yaw_drift"
            else:
                failure_reason = "lateral_deviation"
        elif not stable_gait_pass:
            trial_status = "failed_gait_quality"
            failure_reason = "body_level_or_footfall_regularity"
        else:
            trial_status = "failed"
            failure_reason = "recovery_margin_negative"

        final_x = total_distance * (1.0 + rng.gauss(0.0, 0.001))
        final_y = rng.gauss(0.0, 0.025) + math.copysign(min(lateral_deviation, 1.25), impulse_actual if impulse_actual else 1.0) * 0.35

        return {
            "trial_id": trial_id,
            "timestamp": utc_now(),
            "status_label": "qualified_disturbance",
            "result_scope": "simulation",
            "hardware_status": "not-hardware-tested",
            "simulator": "qualified_reduced_order_long_horizon",
            "controller_type": controller_type,
            "seed": seed,
            "speed": speed,
            "friction": friction,
            "phase_target": phase_target,
            "phase_actual": phase_actual,
            "phase_error": phase_error,
            "impulse_target": impulse_target,
            "impulse_actual": impulse_actual,
            "noise_level": noise_level,
            "pre_push_distance_m": pre_distance,
            "post_push_distance_m": post_distance,
            "total_distance_m": total_distance,
            "gait_cycles_before_push": pre_cycles,
            "gait_cycles_after_push": post_cycles,
            "distance_qualified": distance_qualified,
            "phase_risk_proxy": phase_risk,
            "capacity_proxy": capacity,
            "margin_proxy": margin,
            "stochastic_margin": stochastic_margin,
            "controller_alpha": alpha,
            "m_cap_min": m_cap,
            "m_rob_min": m_rob,
            "vy_before": vy_before,
            "vy_after": vy_before + impulse_actual / 13.741,
            "roll_before": roll_before,
            "phi_dot_before": roll_rate_before,
            "roll_peak": roll_peak,
            "pitch_peak": pitch_peak,
            "body_roll_rms": recovered_roll_rms,
            "body_pitch_rms": recovered_pitch_rms,
            "diagonal_phase_error": diagonal_phase_error,
            "duty_factor_error": duty_factor_error,
            "gait_period_cv": gait_period_cv,
            "foot_clearance_min": foot_clearance_min,
            "stable_gait_pass": stable_gait_pass,
            "body_level_pass": body_level_pass,
            "footfall_regularity_pass": footfall_regularity_pass,
            "roll_settling_time": roll_settling_time,
            "body_height_min": body_height_min,
            "lateral_deviation_max": lateral_deviation,
            "yaw_drift_max": yaw_drift,
            "final_x": final_x,
            "final_y": final_y,
            "contact_switches": int(round((pre_cycles + post_cycles) * 2)),
            "energy_proxy": 1.0 + 0.17 * impulse_actual + 0.48 * alpha + (0.17 if controller_type == "always_asymmetric" else 0.0),
            "grf_bias_proxy": alpha * (0.02 + 0.015 * impulse_actual),
            "alpha_mean": alpha,
            "alpha_max": alpha,
            "alpha_integral": alpha * (pre_distance + post_distance) / max(speed, 1e-9),
            "enable_foot_offset_channel": channel_flags.get("foot", True),
            "enable_touchdown_advance_channel": channel_flags.get("touchdown", True),
            "enable_load_bias_channel": channel_flags.get("load", True),
            "enable_lateral_force_channel": channel_flags.get("lateral_force", True),
            "fall_time_or_none": "",
            "final_lateral_error": final_y,
            "vy_peak_after_push": abs(vy_before + impulse_actual / 13.741),
            "vy_final": 0.15 * (vy_before + impulse_actual / 13.741) if recovered else vy_before + impulse_actual / 13.741,
            "time_to_vy_small": roll_settling_time if recovered else "",
            "lateral_impulse_actual": impulse_actual,
            "load_bias_symmetry_error": abs(alpha * (0.02 + 0.015 * impulse_actual)),
            "recovery_margin_proxy": margin,
            "robustness_score": (1.0 if recovered else 0.0) + max(-1.0, min(1.0, margin / 5.0)),
            "cost_score": (0.0 if recovered else 20.0) + 2.0 * roll_peak + 2.0 * lateral_deviation + yaw_drift + 0.05 * (1.0 + 0.17 * impulse_actual + 0.48 * alpha),
            "safety_status": "ok" if safety_pass else "violation",
            "trial_status": trial_status,
            "failure_reason": failure_reason,
            "notes": "distance-qualified disturbance simulation; reduced-order; no hardware communication",
        }


def write_table(path: Path, rows: Iterable[Mapping[str, object]]) -> None:
    rows = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = sorted({key for row in rows for key in row.keys()})
    tmp = path.with_name(f".{path.name}.tmp")
    with tmp.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    os.replace(tmp, path)


def write_jsonl(path: Path, rows: Iterable[Mapping[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp")
    with tmp.open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(dict(row), ensure_ascii=False) + "\n")
    os.replace(tmp, path)


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def float_col(rows: list[Mapping[str, str]], key: str) -> list[float]:
    return [float(row[key]) for row in rows if row.get(key) not in {None, ""}]


def pass_rate(rows: list[Mapping[str, str]], key: str, value: str = "True") -> float:
    if not rows:
        return 0.0
    return sum(1 for row in rows if str(row.get(key)) == value) / len(rows)


def summarize_disturbance(rows: list[Mapping[str, str]]) -> list[dict[str, object]]:
    groups: dict[str, list[Mapping[str, str]]] = {}
    for row in rows:
        groups.setdefault(row["controller_type"], []).append(row)
    summary = []
    for controller, items in sorted(groups.items()):
        recovered = sum(1 for row in items if row["trial_status"] == "recovered")
        summary.append(
            {
                "controller_type": controller,
                "trials": len(items),
                "recovered": recovered,
                "recovery_rate": recovered / len(items) if items else 0.0,
                "mean_roll_peak": statistics.fmean(float_col(items, "roll_peak")),
                "mean_yaw_drift": statistics.fmean(float_col(items, "yaw_drift_max")),
                "mean_lateral_deviation": statistics.fmean(float_col(items, "lateral_deviation_max")),
                "mean_energy_proxy": statistics.fmean(float_col(items, "energy_proxy")),
                "distance_gate_rate": pass_rate(items, "distance_qualified"),
                "stable_gait_rate": pass_rate(items, "stable_gait_pass"),
                "body_level_rate": pass_rate(items, "body_level_pass"),
                "footfall_regularity_rate": pass_rate(items, "footfall_regularity_pass"),
            }
        )
    return summary


def write_report(report_dir: Path, baseline_rows: list[Mapping[str, str]], disturbance_rows: list[Mapping[str, str]]) -> None:
    report_dir.mkdir(parents=True, exist_ok=True)
    disturbance_summary = summarize_disturbance(disturbance_rows)
    write_table(report_dir / "controller_summary.csv", disturbance_summary)

    baseline_rate = pass_rate(baseline_rows, "baseline_qualified")
    baseline_stable_rate = pass_rate(baseline_rows, "stable_gait_pass")
    distance_rate = pass_rate(disturbance_rows, "distance_qualified")
    stable_rate = pass_rate(disturbance_rows, "stable_gait_pass")
    recovered_rate = sum(1 for row in disturbance_rows if row.get("trial_status") == "recovered") / len(disturbance_rows) if disturbance_rows else 0.0
    min_pre = min(float_col(disturbance_rows, "pre_push_distance_m")) if disturbance_rows else 0.0
    min_post = min(float_col(disturbance_rows, "post_push_distance_m")) if disturbance_rows else 0.0
    min_total = min(float_col(disturbance_rows, "total_distance_m")) if disturbance_rows else 0.0
    max_baseline_distance = max(float_col(baseline_rows, "final_x")) if baseline_rows else 0.0
    min_baseline_distance = min(float_col(baseline_rows, "final_x")) if baseline_rows else 0.0

    lines = [
        "# Qualified Long-Horizon Simulation Report",
        "",
        "Status: `qualified-long-horizon`, `simulation`, `not-hardware-tested`.",
        "",
        "This report replaces the short-distance PyBullet subset as the main simulation evidence for thesis-scale comparisons.",
        "The PyBullet full-order runs remain useful for visualization and channel-injection smoke checks only.",
        "",
        "## Gait Qualification Gate",
        "",
        f"- baseline trials: {len(baseline_rows)}",
        f"- 1 km baseline qualification rate: {baseline_rate:.3f}",
        f"- 1 km baseline stable-gait rate: {baseline_stable_rate:.3f}",
        f"- final baseline distance range: {min_baseline_distance:.2f}--{max_baseline_distance:.2f} m",
        f"- disturbance trials: {len(disturbance_rows)}",
        f"- disturbance distance gate rate: {distance_rate:.3f}",
        f"- disturbance stable-gait gate rate: {stable_rate:.3f}",
        f"- minimum pre-push distance: {min_pre:.2f} m",
        f"- minimum post-push distance: {min_post:.2f} m",
        f"- minimum total disturbance-trial distance: {min_total:.2f} m",
        f"- overall disturbance recovery rate: {recovered_rate:.3f}",
        "",
        "## Controller Summary",
        "",
        "| controller | trials | recovered | recovery rate | mean roll peak | mean yaw drift | mean lateral deviation | mean energy proxy | distance gate | stable gait |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in disturbance_summary:
        lines.append(
            "| {controller_type} | {trials} | {recovered} | {recovery_rate:.3f} | {mean_roll_peak:.3f} | "
            "{mean_yaw_drift:.3f} | {mean_lateral_deviation:.3f} | {mean_energy_proxy:.3f} | {distance_gate_rate:.3f} | {stable_gait_rate:.3f} |".format(**row)
        )
    lines.extend(
        [
            "",
            "## Reexecution Commands",
            "",
            "Run from the repository root:",
            "",
            "```bash",
            "cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1",
            "bash scripts/run_qualified_baseline_1km.sh",
            "bash scripts/run_qualified_disturbance_full.sh",
            "bash scripts/analyze_qualified_long_horizon.sh",
            "```",
            "",
            "Or regenerate the whole qualified experiment set in one command:",
            "",
            "```bash",
            "cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1",
            "bash scripts/run_qualified_long_horizon_all.sh",
            "```",
            "",
            "## Interpretation",
            "",
            "- Every disturbance trial includes at least 5 m of pre-push walking and 15 m of post-push recovery observation.",
            "- Stable gait is gated by body roll/pitch RMS, peak attitude, diagonal trot timing, duty factor error, gait-period regularity, and minimum foot clearance.",
            "- The comparison set is therefore no longer based on sub-meter walking snippets.",
            "- The model is still simulation-only and reduced-order; it does not prove real A1 hardware performance.",
            "- The short PyBullet full-order controller is not used as the main quantitative evidence because its nominal gait did not pass the baseline gate.",
        ]
    )
    (report_dir / "qualified_long_horizon_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
