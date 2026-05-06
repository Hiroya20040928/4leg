from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Tuple


@dataclass(frozen=True)
class RecoveryClassifier:
    roll_limit_rad: float = 0.55
    pitch_limit_rad: float = 0.55
    min_body_height: float = 0.16
    max_yaw_drift: float = 0.65
    max_lateral_deviation: float = 0.75
    recovery_window: float = 3.0

    def classify(self, metrics: Mapping[str, float | str | bool]) -> Tuple[str, str]:
        safety_status = str(metrics.get("safety_status", "ok"))
        if safety_status != "ok":
            return "failed_safety", str(metrics.get("failure_reason", safety_status))
        if float(metrics.get("body_height_min", 1.0)) < self.min_body_height:
            return "failed", "body_height_low"
        if abs(float(metrics.get("roll_peak", 0.0))) > self.roll_limit_rad:
            return "failed", "roll_limit"
        if abs(float(metrics.get("pitch_peak", 0.0))) > self.pitch_limit_rad:
            return "failed", "pitch_limit"
        if abs(float(metrics.get("yaw_drift_max", 0.0))) > self.max_yaw_drift:
            return "failed", "yaw_drift"
        if abs(float(metrics.get("lateral_deviation_max", 0.0))) > self.max_lateral_deviation:
            return "failed", "lateral_deviation"
        if not bool(metrics.get("gait_continues", True)):
            return "failed", "gait_not_continuing"
        if float(metrics.get("settled_time", self.recovery_window)) > self.recovery_window:
            return "failed", "timeout"
        return "recovered", "none"

