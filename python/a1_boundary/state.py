from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List


@dataclass(frozen=True)
class BoundaryState:
    """Reduced lateral-roll state used for projected boundary estimation."""

    y: float
    y_dot: float
    phi: float
    phi_dot: float
    sigma: float

    @property
    def vy(self) -> float:
        return self.y_dot

    def z(self) -> List[float]:
        return [self.sigma, self.y_dot, self.phi, self.phi_dot]

    def as_dict(self) -> Dict[str, float]:
        return {
            "y": self.y,
            "y_dot": self.y_dot,
            "vy": self.y_dot,
            "phi": self.phi,
            "phi_dot": self.phi_dot,
            "sigma": self.sigma,
        }

