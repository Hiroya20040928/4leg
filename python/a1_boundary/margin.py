from __future__ import annotations

import math
from dataclasses import dataclass


def capture_margin(jmax: float, jy_hat: float) -> float:
    return float(jmax) - abs(float(jy_hat))


def robust_margin(jmax: float, jy_hat: float, eps_model: float) -> float:
    return capture_margin(jmax, jy_hat) - float(eps_model)


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge0 == edge1:
        return 1.0 if x >= edge1 else 0.0
    t = min(max((x - edge0) / (edge1 - edge0), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


@dataclass
class CaptureMarginGate:
    """Hysteretic gate mapping robust margin to lateralization alpha."""

    delta_on: float
    delta_off: float
    alpha_smoothing: float = 0.0
    alpha: float = 0.0
    active: bool = False

    def __post_init__(self) -> None:
        if self.delta_off <= self.delta_on:
            raise ValueError("delta_off must be larger than delta_on for hysteresis")
        if not 0.0 <= self.alpha_smoothing <= 1.0:
            raise ValueError("alpha_smoothing must be in [0, 1]")

    def target_alpha(self, m_rob: float) -> float:
        if m_rob <= self.delta_on:
            self.active = True
            return 1.0
        if m_rob >= self.delta_off:
            self.active = False
            return 0.0
        # Smooth transition in the hysteresis band.
        return 1.0 - smoothstep(self.delta_on, self.delta_off, m_rob)

    def update(self, m_rob: float) -> float:
        target = self.target_alpha(float(m_rob))
        if self.alpha_smoothing > 0.0:
            self.alpha = (1.0 - self.alpha_smoothing) * target + self.alpha_smoothing * self.alpha
        else:
            self.alpha = target
        self.alpha = min(max(self.alpha, 0.0), 1.0)
        if math.isnan(self.alpha):
            self.alpha = 1.0
            self.active = True
        return self.alpha

