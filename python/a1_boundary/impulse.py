from __future__ import annotations

from typing import Optional, Tuple


def _require_positive(name: str, value: Optional[float]) -> float:
    if value is None:
        raise ValueError(f"{name} is unknown; do not treat an unverified parameter as a constant")
    if value <= 0:
        raise ValueError(f"{name} must be positive, got {value}")
    return float(value)


def impulse_to_state_jump(
    jy: float,
    vy_minus: float,
    phi_dot_minus: float,
    mass: Optional[float],
    h_imp: Optional[float],
    ix: Optional[float],
) -> Tuple[float, float]:
    """Apply first-order lateral impulse jump.

    vy_plus = vy_minus + Jy / m
    phi_dot_plus = phi_dot_minus + h_imp * Jy / I_x
    """

    m = _require_positive("mass", mass)
    inertia = _require_positive("ix", ix)
    if h_imp is None:
        raise ValueError("h_imp is unknown; record source/confidence before using it")
    return vy_minus + jy / m, phi_dot_minus + float(h_imp) * jy / inertia

