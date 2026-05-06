from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, List, Mapping, Sequence

import numpy as np


def phase_features(sigma: float) -> tuple[float, float]:
    """Periodic phase features for normalized trot phase sigma in [0, 1)."""

    angle = 2.0 * math.pi * (float(sigma) % 1.0)
    return math.sin(angle), math.cos(angle)


def logistic_feature_vector(jy: float, vy: float, phi: float, phi_dot: float, sigma: float) -> np.ndarray:
    s, c = phase_features(sigma)
    return np.array([1.0, jy, vy, phi, phi_dot, s, c, jy * s, jy * c], dtype=float)


class BoundarySurrogate:
    """Interface for projected captureability boundary surrogates."""

    def predict_recovery_probability(self, jy: float, sigma: float, vy: float, phi: float, phi_dot: float) -> float:
        raise NotImplementedError

    def j_at_probability(self, probability: float, sigma: float, vy: float, phi: float, phi_dot: float) -> float:
        raise NotImplementedError

    def j50(self, sigma: float, vy: float = 0.0, phi: float = 0.0, phi_dot: float = 0.0) -> float:
        return self.j_at_probability(0.5, sigma, vy, phi, phi_dot)

    def j95(self, sigma: float, vy: float = 0.0, phi: float = 0.0, phi_dot: float = 0.0) -> float:
        return self.j_at_probability(0.95, sigma, vy, phi, phi_dot)


@dataclass
class LogisticBoundarySurrogate(BoundarySurrogate):
    """Logistic projected boundary model.

    logit(P_recover) = beta0 + beta1*Jy + beta2*vy + beta3*phi + beta4*phi_dot
      + beta5*sin(sigma) + beta6*cos(sigma) + beta7*Jy*sin(sigma) + beta8*Jy*cos(sigma)
    """

    coefficients: np.ndarray = field(default_factory=lambda: np.array([2.0, -0.45, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    regularization: float = 1e-3
    fitted: bool = False
    metadata: dict = field(default_factory=dict)

    @staticmethod
    def _sigmoid(v: np.ndarray | float) -> np.ndarray | float:
        return 1.0 / (1.0 + np.exp(-np.clip(v, -60.0, 60.0)))

    @classmethod
    def from_records(cls, records: Iterable[Mapping[str, object]]) -> "LogisticBoundarySurrogate":
        model = cls()
        model.fit_records(records)
        return model

    def fit_records(self, records: Iterable[Mapping[str, object]]) -> None:
        xs: List[np.ndarray] = []
        ys: List[float] = []
        for r in records:
            status = str(r.get("trial_status", r.get("status", "")))
            if status == "failed_safety":
                y = 0.0
            elif "recovered" in status or str(r.get("recovered", "")).lower() == "true":
                y = 1.0
            else:
                y = 0.0
            xs.append(
                logistic_feature_vector(
                    float(r.get("impulse_actual", r.get("Jy", r.get("impulse_target", 0.0)))),
                    float(r.get("vy_before", r.get("vy", 0.0))),
                    float(r.get("roll_before", r.get("phi", 0.0))),
                    float(r.get("phi_dot_before", r.get("phi_dot", 0.0))),
                    float(r.get("phase_actual", r.get("sigma", r.get("phase_target", 0.0)))),
                )
            )
            ys.append(y)
        if not xs:
            self.metadata["fit_warning"] = "no records; default coefficients retained"
            return
        self.fit(np.vstack(xs), np.asarray(ys, dtype=float))

    def fit(self, x: np.ndarray, y: np.ndarray) -> None:
        if len(set(y.tolist())) < 2:
            # Degenerate quick data can happen; keep a conservative decreasing default.
            success_rate = float(np.mean(y)) if len(y) else 0.0
            self.coefficients = np.array([math.log((success_rate + 0.05) / (1.05 - success_rate)), -0.45, 0, 0, 0, 0, 0, 0, 0], dtype=float)
            self.fitted = False
            self.metadata["fit_warning"] = "single-class labels; default impulse slope retained"
            return

        try:
            from scipy.optimize import minimize

            def loss(beta: np.ndarray) -> float:
                logits = x @ beta
                p = self._sigmoid(logits)
                nll = -np.sum(y * np.log(p + 1e-12) + (1.0 - y) * np.log(1.0 - p + 1e-12))
                return float(nll + self.regularization * np.sum(beta * beta))

            result = minimize(loss, self.coefficients, method="BFGS")
            self.coefficients = np.asarray(result.x, dtype=float)
            self.fitted = bool(result.success)
            self.metadata["optimizer_success"] = bool(result.success)
            self.metadata["optimizer_message"] = str(result.message)
        except Exception as exc:  # pragma: no cover - fallback path
            beta = self.coefficients.copy()
            lr = 0.05
            for _ in range(800):
                p = self._sigmoid(x @ beta)
                grad = x.T @ (p - y) / max(len(y), 1) + self.regularization * beta
                beta -= lr * grad
            self.coefficients = beta
            self.fitted = True
            self.metadata["fit_warning"] = f"used gradient fallback: {exc}"

    def predict_recovery_probability(self, jy: float, sigma: float, vy: float = 0.0, phi: float = 0.0, phi_dot: float = 0.0) -> float:
        x = logistic_feature_vector(jy, vy, phi, phi_dot, sigma)
        return float(self._sigmoid(float(x @ self.coefficients)))

    def j_at_probability(self, probability: float, sigma: float, vy: float = 0.0, phi: float = 0.0, phi_dot: float = 0.0) -> float:
        p = min(max(float(probability), 1e-6), 1.0 - 1e-6)
        target = math.log(p / (1.0 - p))
        s, c = phase_features(sigma)
        b = self.coefficients
        base = b[0] + b[2] * vy + b[3] * phi + b[4] * phi_dot + b[5] * s + b[6] * c
        slope = b[1] + b[7] * s + b[8] * c
        if abs(slope) < 1e-9:
            return float("inf")
        return max(0.0, float((target - base) / slope))

    def to_json(self, path: str | Path) -> None:
        payload = {
            "model": "logistic_projected_capture_boundary",
            "coefficients": self.coefficients.tolist(),
            "fitted": self.fitted,
            "metadata": self.metadata,
        }
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(payload, indent=2), encoding="utf-8")

    @classmethod
    def from_json(cls, path: str | Path) -> "LogisticBoundarySurrogate":
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(
            coefficients=np.asarray(payload["coefficients"], dtype=float),
            fitted=bool(payload.get("fitted", False)),
            metadata=dict(payload.get("metadata", {})),
        )

