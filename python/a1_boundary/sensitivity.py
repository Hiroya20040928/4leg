from __future__ import annotations

from typing import Callable, Dict


def finite_difference_sensitivity(
    fn: Callable[[Dict[str, float]], float],
    point: Dict[str, float],
    step: float = 1e-3,
) -> Dict[str, float]:
    base = dict(point)
    out: Dict[str, float] = {}
    for key, value in point.items():
        plus = dict(base)
        minus = dict(base)
        plus[key] = value + step
        minus[key] = value - step
        out[key] = (fn(plus) - fn(minus)) / (2.0 * step)
    return out

