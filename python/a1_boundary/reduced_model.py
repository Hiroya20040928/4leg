from __future__ import annotations

import math
from dataclasses import dataclass

from .state import BoundaryState


@dataclass(frozen=True)
class LateralRollParams:
    omega_y: float = 3.2
    roll_stiffness: float = 18.0
    roll_damping: float = 2.5
    roll_weight: float = 1.0
    velocity_weight: float = 0.8


def lateral_roll_risk_proxy(state: BoundaryState, params: LateralRollParams | None = None) -> float:
    """Analytical proxy used only as an initial boundary-search guess."""

    p = params or LateralRollParams()
    phase_penalty = 1.0 + 0.25 * (1.0 - math.cos(2.0 * math.pi * state.sigma))
    velocity_term = p.velocity_weight * abs(state.y_dot)
    roll_term = p.roll_weight * (abs(state.phi) + 0.35 * abs(state.phi_dot))
    lateral_lip_term = abs(state.y + state.y_dot / max(p.omega_y, 1e-6))
    return phase_penalty * (velocity_term + roll_term + lateral_lip_term)


def analytic_jmax_guess(
    state: BoundaryState,
    base_impulse: float = 6.0,
    params: LateralRollParams | None = None,
) -> float:
    """Conservative phase/roll-aware initial guess for recoverable impulse."""

    risk = lateral_roll_risk_proxy(state, params)
    phase_capacity = 1.0 + 0.15 * math.cos(2.0 * math.pi * state.sigma)
    return max(0.0, base_impulse * phase_capacity - 2.0 * risk)

