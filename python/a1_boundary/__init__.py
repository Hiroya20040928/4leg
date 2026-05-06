"""Boundary and margin tools for conditional lateralization."""

from .state import BoundaryState
from .impulse import impulse_to_state_jump
from .margin import CaptureMarginGate, capture_margin, robust_margin
from .surrogate import BoundarySurrogate, LogisticBoundarySurrogate, phase_features

__all__ = [
    "BoundaryState",
    "impulse_to_state_jump",
    "capture_margin",
    "robust_margin",
    "CaptureMarginGate",
    "BoundarySurrogate",
    "LogisticBoundarySurrogate",
    "phase_features",
]

