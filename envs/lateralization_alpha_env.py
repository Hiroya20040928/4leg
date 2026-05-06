from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Any

import numpy as np

try:
    import gymnasium as gym
    from gymnasium import spaces
except Exception:  # pragma: no cover - exercised only when gymnasium exists.
    gym = None
    spaces = None


@dataclass
class AlphaEnvConfig:
    mass: float = 13.741
    speed: float = 0.35
    friction: float = 0.8
    jmax_default: float = 5.0
    eps_model_default: float = 0.7
    c_fall: float = 8.0
    c_roll: float = 1.2
    c_lateral: float = 1.0
    c_yaw: float = 0.3
    c_energy: float = 0.05
    c_alpha: float = 0.25
    c_nominal: float = 2.0


class LateralizationAlphaEnv(gym.Env if gym else object):
    """One-step structured alpha-gate environment.

    The action is only ``alpha in [0, 1]``. The foot placement, touchdown,
    load, and lateral-force equations remain outside this environment. This is
    an optional reduced-order scaffold for policy-code development; it is not
    full-order evidence and must not be reported as a trained robot controller
    without additional saved policy and PyBullet evaluation artifacts.
    """

    metadata = {"render_modes": []}

    def __init__(self, config: AlphaEnvConfig | None = None, seed: int | None = None):
        self.config = config or AlphaEnvConfig()
        self.rng = random.Random(seed)
        self.last_alpha = 0.0
        self.state = self._sample_state()
        if spaces is not None:
            self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(11,), dtype=np.float32)
            self.action_space = spaces.Box(low=0.0, high=1.0, shape=(1,), dtype=np.float32)

    def _sample_state(self) -> np.ndarray:
        sigma = self.rng.random()
        no_push = self.rng.random() < 0.25
        jy = 0.0 if no_push else self.rng.uniform(0.0, 8.0)
        side = -1.0 if self.rng.random() < 0.5 else 1.0
        jy *= side
        vy = jy / max(self.config.mass, 1e-9) + self.rng.uniform(-0.04, 0.04)
        phi = self.rng.uniform(-0.10, 0.10) + 0.015 * side * abs(jy)
        phi_dot = self.rng.uniform(-0.30, 0.30) + 0.05 * side * abs(jy)
        phase_gain = 0.85 + 0.25 * math.cos(2.0 * math.pi * sigma)
        friction_gain = max(0.4, min(1.2, self.config.friction))
        jmax = self.config.jmax_default * phase_gain * friction_gain
        m_cap = jmax - abs(jy)
        m_rob = m_cap - self.config.eps_model_default
        return np.asarray(
            [
                sigma,
                math.sin(2.0 * math.pi * sigma),
                math.cos(2.0 * math.pi * sigma),
                jy,
                vy,
                phi,
                phi_dot,
                m_cap,
                m_rob,
                self.config.speed,
                self.config.friction,
            ],
            dtype=np.float32,
        )

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        if seed is not None:
            self.rng.seed(seed)
        self.last_alpha = 0.0
        self.state = self._sample_state()
        return self.state.copy(), {"note": "reduced_order_alpha_scaffold"}

    def step(self, action):
        alpha = float(np.asarray(action, dtype=np.float32).reshape(-1)[0])
        alpha = max(0.0, min(1.0, alpha))
        self.last_alpha = alpha
        sigma, _, _, jy, vy, phi, phi_dot, _m_cap, m_rob, _speed, _friction = [float(x) for x in self.state]
        nominal = abs(jy) < 1e-6
        required_alpha = max(0.0, min(1.0, -m_rob / 4.0))
        alpha_deficit = max(0.0, required_alpha - alpha)
        roll_proxy = abs(phi) + 0.10 * alpha_deficit
        lateral_proxy = abs(vy) + 0.25 * alpha_deficit
        yaw_proxy = 0.02 + 0.08 * alpha if nominal else 0.04 * alpha
        energy_proxy = 1.0 + 0.8 * alpha
        failed = (m_rob < -0.5 and alpha_deficit > 0.35) or roll_proxy > 0.65 or lateral_proxy > 0.85
        recovered_reward = 2.0 if not failed else 0.0
        nominal_penalty = alpha if nominal else 0.0
        reward = (
            recovered_reward
            - self.config.c_fall * float(failed)
            - self.config.c_roll * roll_proxy
            - self.config.c_lateral * lateral_proxy
            - self.config.c_yaw * yaw_proxy
            - self.config.c_energy * energy_proxy
            - self.config.c_alpha * alpha
            - self.config.c_nominal * nominal_penalty
        )
        info = {
            "alpha": alpha,
            "required_alpha_proxy": required_alpha,
            "recovered_proxy": not failed,
            "nominal": nominal,
            "roll_proxy": roll_proxy,
            "lateral_proxy": lateral_proxy,
        }
        terminated = True
        truncated = False
        self.state = self._sample_state()
        return self.state.copy(), float(reward), terminated, truncated, info
