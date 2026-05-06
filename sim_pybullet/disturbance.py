from __future__ import annotations


def impulse_to_force(jy: float, duration: float) -> float:
    if duration <= 0:
        raise ValueError("pulse duration must be positive")
    return float(jy) / float(duration)

