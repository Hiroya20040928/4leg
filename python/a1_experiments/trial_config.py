from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional


@dataclass(frozen=True)
class TrialConfig:
    trial_id: str
    simulator: str
    controller_type: str
    seed: int
    speed: float
    friction: float
    phase_target: float
    impulse_target: float
    pulse_duration: float
    noise_level: str = "none"
    status_label: str = "quick"

    def as_dict(self) -> Dict[str, object]:
        return asdict(self)


@dataclass
class TrialResult:
    trial_id: str
    timestamp: str
    git_hash: str
    simulator: str
    controller_type: str
    seed: int
    speed: float
    friction: float
    phase_target: float
    phase_actual: float
    phase_error: float
    impulse_target: float
    impulse_actual: float
    pulse_duration: float
    force_command: float
    vy_before: float
    vy_after: float
    roll_before: float
    roll_peak: float
    roll_settling_time: float
    phi_dot_before: float
    body_height_min: float
    lateral_deviation_max: float
    yaw_drift_max: float
    steps_to_recovery: int
    energy_proxy: float
    grf_bias_proxy: float
    contact_sequence: str
    alpha_time_series_summary: str
    m_cap_min: float
    m_rob_min: float
    safety_status: str
    trial_status: str
    failure_reason: str
    notes: str = ""
    status_label: str = "quick"
    result_scope: str = "simulation"
    hardware_status: str = "not-hardware-tested"
    extra: Dict[str, object] = field(default_factory=dict)

    def as_dict(self) -> Dict[str, object]:
        payload = asdict(self)
        extra = payload.pop("extra", {})
        payload.update(extra)
        return payload

