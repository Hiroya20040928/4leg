from __future__ import annotations

from dataclasses import dataclass
from itertools import product
from typing import Iterable, Iterator, List


@dataclass(frozen=True)
class BoundaryGridSpec:
    phase_bins: int
    impulses: List[float]
    vy_values: List[float]
    phi_values: List[float]
    phi_dot_values: List[float]


def phase_bins(count: int) -> List[float]:
    if count <= 0:
        raise ValueError("phase bin count must be positive")
    return [i / float(count) for i in range(count)]


def generate_boundary_grid(spec: BoundaryGridSpec) -> Iterator[dict]:
    for sigma, jy, vy, phi, phi_dot in product(
        phase_bins(spec.phase_bins),
        spec.impulses,
        spec.vy_values,
        spec.phi_values,
        spec.phi_dot_values,
    ):
        yield {
            "sigma": sigma,
            "Jy": jy,
            "vy": vy,
            "phi": phi,
            "phi_dot": phi_dot,
        }


def impulse_range(start: float, stop: float, step: float) -> List[float]:
    if step <= 0:
        raise ValueError("step must be positive")
    values: List[float] = []
    x = start
    while x <= stop + 1e-9:
        values.append(round(x, 10))
        x += step
    return values

