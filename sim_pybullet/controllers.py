from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Mapping

from a1_boundary.margin import CaptureMarginGate, capture_margin, robust_margin
from a1_boundary.surrogate import LogisticBoundarySurrogate


LEGS = ("FL", "FR", "RL", "RR")
LEFT_LEGS = {"FL", "RL"}
RIGHT_LEGS = {"FR", "RR"}
CHANNEL_KEYS = {
    "foot": "enable_foot_offset_channel",
    "touchdown": "enable_touchdown_advance_channel",
    "load": "enable_load_bias_channel",
    "lateral_force": "enable_lateral_force_channel",
}


def _sat(value: float, limit: float) -> float:
    return max(-abs(limit), min(abs(limit), float(value)))


def _sign(value: float) -> float:
    if value > 0:
        return 1.0
    if value < 0:
        return -1.0
    return 0.0


@dataclass
class ControllerOutput:
    alpha: float
    m_cap: float
    m_rob: float
    leg_commands: Dict[str, Dict[str, float]]
    contact_sequence: str
    channel_flags: Dict[str, bool] = field(default_factory=dict)
    notes: str = ""


@dataclass
class PhaseEstimator:
    nominal_trot_frequency: float = 2.0

    def phase_at(self, time_s: float) -> float:
        return (time_s * self.nominal_trot_frequency) % 1.0


@dataclass
class PushImpulseEstimator:
    mass: float | None = None

    def estimate_from_velocity_jump(self, vy_before: float, vy_after: float, fallback_jy: float) -> float:
        if self.mass is None or self.mass <= 0:
            return float(fallback_jy)
        return self.mass * (float(vy_after) - float(vy_before))


@dataclass
class LateralizationPolicy:
    """Signed left-right recovery command generator.

    This policy does not define a brand-new gait. It keeps the symmetric trot as
    the base gait and adds signed lateralization channels when the surrounding
    controller chooses a nonzero alpha.

    The hand-tuned baseline is:

    ``s = sign(J_y_hat)``

    ``A_foot = sat(kJ |J_y_hat| + kv |v_y| + kphi |phi| + kw |phi_dot|,
    max_lateral_foot_offset)``

    ``A_td = sat(cv |v_y| + cw |phi_dot|, max_touchdown_advance)``

    ``A_load = sat(lphi |phi| + lw |phi_dot|, max_grf_bias)``

    For leg group ``G in {L, R}`` with ``s_L = +1`` and ``s_R = -1``:

    ``foot_offset_G = s * s_G * A_foot``

    ``touchdown_advance_G = -s * s_G * A_td``

    ``lambda_z_G = s * s_G * A_load``

    ``f_y_G = s * s_G * A_foot``

    Finally, the mean load bias is subtracted so that
    ``lambda_z_L + lambda_z_R = 0`` exactly. In PyBullet, ``lambda_z`` and
    ``f_y`` are realized as simulation-only link forces; they are not hardware
    WBC commands.
    """

    params: Mapping[str, float]

    def channel_flags(self) -> Dict[str, bool]:
        return {key: _bool_param(self.params, param, True) for key, param in CHANNEL_KEYS.items()}

    def group_commands(self, jy_hat: float, vy: float, phi: float, phi_dot: float) -> Dict[str, Dict[str, float]]:
        s = _sign(jy_hat)
        if s == 0.0:
            return {
                "L": {"foot_offset": 0.0, "touchdown_advance": 0.0, "lambda_z": 0.0, "f_y": 0.0},
                "R": {"foot_offset": 0.0, "touchdown_advance": 0.0, "lambda_z": 0.0, "f_y": 0.0},
            }

        max_foot = float(self.params.get("max_lateral_foot_offset", 0.045))
        max_td = float(self.params.get("max_touchdown_advance", 0.04))
        max_grf = float(self.params.get("max_grf_bias", 0.18))
        lateral_mag = _sat(
            float(self.params.get("kJ", 0.007)) * abs(jy_hat)
            + float(self.params.get("kv", 0.015)) * abs(vy)
            + float(self.params.get("kphi", 0.03)) * abs(phi)
            + float(self.params.get("kw", 0.01)) * abs(phi_dot),
            max_foot,
        )
        td_mag = _sat(
            float(self.params.get("cv", 0.015)) * abs(vy)
            + float(self.params.get("cw", 0.008)) * abs(phi_dot),
            max_td,
        )
        load_mag = _sat(
            float(self.params.get("lphi", 0.6)) * abs(phi)
            + float(self.params.get("lw", 0.08)) * abs(phi_dot),
            max_grf,
        )

        out: Dict[str, Dict[str, float]] = {}
        for group, s_i in (("L", 1.0), ("R", -1.0)):
            out[group] = {
                "foot_offset": s * s_i * lateral_mag,
                "touchdown_advance": -s * s_i * td_mag,
                "lambda_z": s * s_i * load_mag,
                "f_y": s * s_i * lateral_mag,
            }

        # Enforce Delta lambda_z,L + Delta lambda_z,R = 0 exactly.
        mean_load = 0.5 * (out["L"]["lambda_z"] + out["R"]["lambda_z"])
        out["L"]["lambda_z"] -= mean_load
        out["R"]["lambda_z"] -= mean_load
        flags = self.channel_flags()
        for group in ("L", "R"):
            if not flags["foot"]:
                out[group]["foot_offset"] = 0.0
            if not flags["touchdown"]:
                out[group]["touchdown_advance"] = 0.0
            if not flags["load"]:
                out[group]["lambda_z"] = 0.0
            if not flags["lateral_force"]:
                out[group]["f_y"] = 0.0
        return out


@dataclass
class HybridStanceSwingMapper:
    """Maps left-right policy outputs onto the current trot contact mode."""

    def contact_mode(self, sigma: float) -> Dict[str, List[str]]:
        phase = sigma % 1.0
        if phase < 0.5:
            stance = ["FL", "RR"]
            swing = ["FR", "RL"]
            next_touchdown = ["FR", "RL"]
        else:
            stance = ["FR", "RL"]
            swing = ["FL", "RR"]
            next_touchdown = ["FL", "RR"]
        return {"stance": stance, "swing": swing, "next_touchdown": next_touchdown}

    def map_commands(self, sigma: float, group_commands: Mapping[str, Mapping[str, float]], alpha: float) -> tuple[Dict[str, Dict[str, float]], str]:
        mode = self.contact_mode(sigma)
        leg_commands: Dict[str, Dict[str, float]] = {
            leg: {"foot_offset_y": 0.0, "touchdown_advance": 0.0, "lambda_z_bias": 0.0, "f_y_bias": 0.0}
            for leg in LEGS
        }
        for leg in mode["stance"]:
            group = "L" if leg in LEFT_LEGS else "R"
            leg_commands[leg]["lambda_z_bias"] = alpha * float(group_commands[group]["lambda_z"])
            leg_commands[leg]["f_y_bias"] = alpha * float(group_commands[group]["f_y"])
        for leg in mode["next_touchdown"]:
            group = "L" if leg in LEFT_LEGS else "R"
            leg_commands[leg]["foot_offset_y"] = alpha * float(group_commands[group]["foot_offset"])
            leg_commands[leg]["touchdown_advance"] = alpha * float(group_commands[group]["touchdown_advance"])
        sequence = f"stance={'+'.join(mode['stance'])};swing={'+'.join(mode['swing'])};next_td={'+'.join(mode['next_touchdown'])}"
        return leg_commands, sequence


@dataclass
class SafetyMonitor:
    limits: Mapping[str, float]

    def check(self, metrics: Mapping[str, float]) -> tuple[str, str]:
        checks = [
            ("roll_limit", abs(float(metrics.get("roll_peak", 0.0))), float(self.limits.get("roll_limit_rad", 0.55))),
            ("pitch_limit", abs(float(metrics.get("pitch_peak", 0.0))), float(self.limits.get("pitch_limit_rad", 0.55))),
            ("body_height_low", -float(metrics.get("body_height_min", 1.0)), -float(self.limits.get("min_body_height", 0.16))),
            ("yaw_drift", abs(float(metrics.get("yaw_drift_max", 0.0))), float(self.limits.get("max_yaw_drift", 0.65))),
            ("lateral_deviation", abs(float(metrics.get("lateral_deviation_max", 0.0))), float(self.limits.get("max_lateral_deviation", 0.75))),
        ]
        for reason, value, limit in checks:
            if value > limit:
                return "violation", reason
        if bool(metrics.get("nan_command", False)):
            return "violation", "nan_command"
        if bool(metrics.get("simulation_explosion", False)):
            return "violation", "simulation_explosion"
        if int(metrics.get("contacts", 2)) < int(self.limits.get("min_contacts", 2)):
            return "violation", "contact_loss"
        return "ok", "none"


@dataclass
class BaseTrotController:
    controller_params: Mapping[str, float]
    boundary_params: Mapping[str, float]
    surrogate: LogisticBoundarySurrogate = field(default_factory=LogisticBoundarySurrogate)
    mapper: HybridStanceSwingMapper = field(default_factory=HybridStanceSwingMapper)
    policy: LateralizationPolicy | None = None

    def __post_init__(self) -> None:
        if self.policy is None:
            self.policy = LateralizationPolicy(self.controller_params)

    def estimate_jmax(self, sigma: float, vy: float, phi: float, phi_dot: float) -> float:
        j_default = float(self.boundary_params.get("jmax_default", 5.0))
        j_model = self.surrogate.j50(sigma=sigma, vy=vy, phi=phi, phi_dot=phi_dot)
        if math.isfinite(j_model) and j_model > 0.0:
            return 0.5 * j_default + 0.5 * j_model
        return j_default

    def alpha_for_margin(self, m_rob: float) -> float:
        return 0.0

    def compute(self, sigma: float, jy_hat: float, vy: float, phi: float, phi_dot: float) -> ControllerOutput:
        jmax = self.estimate_jmax(sigma, vy, phi, phi_dot)
        eps = float(self.boundary_params.get("eps_model_default", 0.7))
        m_cap = capture_margin(jmax, jy_hat)
        m_rob = robust_margin(jmax, jy_hat, eps)
        alpha = self.alpha_for_margin(m_rob)
        assert self.policy is not None
        group_commands = self.policy.group_commands(jy_hat, vy, phi, phi_dot)
        leg_commands, contact_sequence = self.mapper.map_commands(sigma, group_commands, alpha)
        return ControllerOutput(
            alpha=alpha,
            m_cap=m_cap,
            m_rob=m_rob,
            leg_commands=leg_commands,
            contact_sequence=contact_sequence,
            channel_flags=self.policy.channel_flags(),
        )


class SymmetricTrotController(BaseTrotController):
    def alpha_for_margin(self, m_rob: float) -> float:
        return 0.0


class AlwaysAsymmetricController(BaseTrotController):
    def alpha_for_margin(self, m_rob: float) -> float:
        return 1.0


@dataclass
class ConditionalLateralizationController(BaseTrotController):
    gate: CaptureMarginGate | None = None

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.gate is None:
            self.gate = CaptureMarginGate(
                delta_on=float(self.boundary_params.get("delta_on", 0.6)),
                delta_off=float(self.boundary_params.get("delta_off", 0.84)),
                alpha_smoothing=float(self.boundary_params.get("alpha_smoothing", 0.15)),
            )

    def alpha_for_margin(self, m_rob: float) -> float:
        assert self.gate is not None
        return self.gate.update(m_rob)


class LearnedAlphaConditionalController(ConditionalLateralizationController):
    """Optional alpha-policy hook.

    This class is intentionally conservative. Unless explicit learned weights are
    provided in the parameter dictionary, it falls back to the hand-designed
    conditional margin gate. It must not be described as trained without saved
    policy weights and evaluation artifacts.
    """


def _bool_param(params: Mapping[str, object], key: str, default: bool) -> bool:
    value = params.get(key, default)
    if isinstance(value, str):
        return value.strip().lower() not in {"0", "false", "no", "off"}
    return bool(value)


def _with_channel_flags(params: Mapping[str, float], **flags: bool) -> Dict[str, float]:
    merged: Dict[str, float] = dict(params)
    for short_key, enabled in flags.items():
        merged[CHANNEL_KEYS[short_key]] = bool(enabled)  # type: ignore[assignment]
    return merged


def estimate_capture_point_gain(mass: float, com_height: float, safety_scale: float = 1.0) -> dict[str, float]:
    """Estimate an initial lateral foot-gain from capture-point theory.

    With ``omega0 = sqrt(g / z_c)`` and ``Delta xi_y = Delta v_y / omega0``,
    a lateral impulse gives ``Delta v_y = J_y / m``. Therefore an interpretable
    initial guess for the impulse-to-foot-offset gain is
    ``kJ_cp = safety_scale / (mass * omega0)``. Saturation by
    ``max_lateral_foot_offset`` is still required for A1 kinematic safety.
    """

    if mass <= 0.0:
        raise ValueError("mass must be positive")
    if com_height <= 0.0:
        raise ValueError("com_height must be positive")
    omega0 = math.sqrt(9.81 / float(com_height))
    kJ_cp = float(safety_scale) / (float(mass) * omega0)
    return {
        "omega0": omega0,
        "kJ_capture_point_guess": kJ_cp,
        "recommended_safe_min": 0.25 * kJ_cp,
        "recommended_safe_max": 1.50 * kJ_cp,
    }


def make_controller(controller_type: str, controller_params: Mapping[str, float], boundary_params: Mapping[str, float]) -> BaseTrotController:
    if controller_type == "symmetric":
        return SymmetricTrotController(controller_params, boundary_params)
    if controller_type == "always_asymmetric":
        return AlwaysAsymmetricController(controller_params, boundary_params)
    if controller_type in {"conditional_all_channels", "optimized_conditional"}:
        params = _with_channel_flags(
            controller_params,
            foot=True,
            touchdown=True,
            load=True,
            lateral_force=True,
        )
        return ConditionalLateralizationController(params, boundary_params)
    if controller_type == "learned_alpha_conditional":
        params = _with_channel_flags(
            controller_params,
            foot=True,
            touchdown=True,
            load=True,
            lateral_force=True,
        )
        return LearnedAlphaConditionalController(params, boundary_params)
    if controller_type == "conditional_foot_only":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=True, touchdown=False, load=False, lateral_force=False),
            boundary_params,
        )
    if controller_type == "conditional_touchdown_only":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=False, touchdown=True, load=False, lateral_force=False),
            boundary_params,
        )
    if controller_type == "conditional_load_only":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=False, touchdown=False, load=True, lateral_force=False),
            boundary_params,
        )
    if controller_type == "conditional_lateral_force_only":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=False, touchdown=False, load=False, lateral_force=True),
            boundary_params,
        )
    if controller_type == "conditional_no_foot":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=False, touchdown=True, load=True, lateral_force=True),
            boundary_params,
        )
    if controller_type == "conditional_no_touchdown":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=True, touchdown=False, load=True, lateral_force=True),
            boundary_params,
        )
    if controller_type == "conditional_no_load":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=True, touchdown=True, load=False, lateral_force=True),
            boundary_params,
        )
    if controller_type == "conditional_no_lateral_force":
        return ConditionalLateralizationController(
            _with_channel_flags(controller_params, foot=True, touchdown=True, load=True, lateral_force=False),
            boundary_params,
        )
    if controller_type == "conditional":
        return ConditionalLateralizationController(controller_params, boundary_params)
    known = [
        "symmetric",
        "always_asymmetric",
        "conditional",
        "conditional_all_channels",
        "conditional_foot_only",
        "conditional_touchdown_only",
        "conditional_load_only",
        "conditional_lateral_force_only",
        "conditional_no_foot",
        "conditional_no_touchdown",
        "conditional_no_load",
        "conditional_no_lateral_force",
        "optimized_conditional",
        "learned_alpha_conditional",
    ]
    raise ValueError(f"unknown controller_type: {controller_type}; expected one of {', '.join(known)}")
