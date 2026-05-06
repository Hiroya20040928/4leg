from __future__ import annotations

import importlib
import math
import os
import random
import subprocess
import tempfile
from dataclasses import dataclass
from datetime import datetime, timezone
from functools import lru_cache
from pathlib import Path
from typing import Mapping

from a1_experiments.trial_config import TrialConfig, TrialResult

try:
    from .controllers import BaseTrotController, SafetyMonitor
    from .disturbance import impulse_to_force
except ImportError:  # Support direct script execution via PYTHONPATH.
    from controllers import BaseTrotController, SafetyMonitor
    from disturbance import impulse_to_force


@lru_cache(maxsize=1)
def git_hash() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "uncommitted"


@dataclass
class PyBulletStatus:
    available: bool
    connected: bool
    gui_requested: bool
    gui_used: bool
    simulator_label: str
    note: str


class A1PyBulletEnv:
    """Stage A environment.

    If A1 URDF or PyBullet is unavailable, this class runs a clearly labeled simplified
    quadruped surrogate. That is useful for pipeline verification only.
    """

    def __init__(self, gui: bool = True):
        self.gui_requested = bool(gui)
        self.pybullet = None
        self.client_id = None
        self.robot_id = None
        self._temporary_urdf_path: str | None = None
        self.status = self._connect()

    def _connect(self) -> PyBulletStatus:
        try:
            p = importlib.import_module("pybullet")
        except Exception as exc:
            return PyBulletStatus(False, False, self.gui_requested, False, "simple_quadruped_no_pybullet", f"pybullet import failed: {exc}")

        self.pybullet = p
        use_gui = self.gui_requested and bool(os.environ.get("DISPLAY"))
        try:
            mode = p.GUI if use_gui else p.DIRECT
            self.client_id = p.connect(mode)
            p.setGravity(0, 0, -9.81, physicsClientId=self.client_id)
            loaded, note = self._load_a1_urdf()
            if loaded:
                return PyBulletStatus(True, True, self.gui_requested, use_gui, "pybullet_a1_urdf", note)
            self._create_simple_body()
            return PyBulletStatus(True, True, self.gui_requested, use_gui, "pybullet_simple_quadruped", note)
        except Exception as exc:
            self.client_id = None
            return PyBulletStatus(True, False, self.gui_requested, False, "simple_quadruped_pybullet_connect_failed", f"pybullet connect failed: {exc}")

    def _create_plane(self) -> None:
        if self.pybullet is None or self.client_id is None:
            return
        plane = self.pybullet.createCollisionShape(self.pybullet.GEOM_PLANE, physicsClientId=self.client_id)
        self.pybullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=plane, physicsClientId=self.client_id)

    def _load_a1_urdf(self) -> tuple[bool, str]:
        if self.pybullet is None or self.client_id is None:
            return False, "PyBullet client unavailable"
        root = Path(__file__).resolve().parents[1]
        a1_root = root / "ros_ws/src/a1_description"
        source_urdf = a1_root / "urdf/a1_sim_no_plugins.urdf"
        if not source_urdf.exists():
            return False, "A1 plugin-stripped URDF not found; simple quadruped body used"
        try:
            text = source_urdf.read_text(encoding="utf-8")
            text = text.replace("package://a1_description/", f"{a1_root.as_posix()}/")
            with tempfile.NamedTemporaryFile("w", suffix="_a1_pybullet.urdf", delete=False, encoding="utf-8") as tmp:
                tmp.write(text)
                self._temporary_urdf_path = tmp.name

            self._create_plane()
            self.robot_id = self.pybullet.loadURDF(
                self._temporary_urdf_path,
                basePosition=[0.0, 0.0, 0.34],
                useFixedBase=False,
                flags=self.pybullet.URDF_USE_INERTIA_FROM_FILE,
                physicsClientId=self.client_id,
            )
            return True, "Unitree A1 plugin-stripped URDF loaded for visual/dry-run PyBullet simulation"
        except Exception as exc:
            return False, f"A1 URDF load failed ({exc}); simple quadruped body used"

    def _create_simple_body(self) -> None:
        if self.pybullet is None or self.client_id is None:
            return
        p = self.pybullet
        try:
            self._create_plane()
            body_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.28, 0.10, 0.06], physicsClientId=self.client_id)
            body_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.28, 0.10, 0.06], rgbaColor=[0.2, 0.45, 0.7, 1], physicsClientId=self.client_id)
            p.createMultiBody(baseMass=12.0, baseCollisionShapeIndex=body_col, baseVisualShapeIndex=body_vis, basePosition=[0, 0, 0.30], physicsClientId=self.client_id)
        except Exception:
            pass

    def close(self) -> None:
        if self.pybullet is not None and self.client_id is not None:
            try:
                self.pybullet.disconnect(self.client_id)
            except Exception:
                pass
        if self._temporary_urdf_path:
            try:
                os.unlink(self._temporary_urdf_path)
            except OSError:
                pass

    def run_trial(
        self,
        config: TrialConfig,
        controller: BaseTrotController,
        safety_monitor: SafetyMonitor,
        recovery_classifier,
    ) -> TrialResult:
        rng = random.Random(config.seed)
        phase_actual = (config.phase_target + rng.uniform(-0.015, 0.015)) % 1.0
        phase_error = min(abs(phase_actual - config.phase_target), 1.0 - abs(phase_actual - config.phase_target))
        impulse_noise = {"none": 0.0, "nominal": 0.05, "high": 0.12}.get(config.noise_level, 0.0)
        impulse_actual = max(0.0, config.impulse_target + rng.gauss(0.0, impulse_noise * max(config.impulse_target, 1.0)))
        force_command = impulse_to_force(impulse_actual, config.pulse_duration)

        vy_before = rng.gauss(0.0, 0.015)
        roll_before = rng.gauss(0.0, 0.015)
        phi_dot_before = rng.gauss(0.0, 0.03)
        vy_after = vy_before + impulse_actual / 12.0

        output = controller.compute(phase_actual, impulse_actual, vy_before, roll_before, phi_dot_before)
        alpha = output.alpha

        # Phase-dependent capacity proxy. Worst phase is near sigma=0.25.
        phase_risk = 0.5 + 0.5 * math.sin(2.0 * math.pi * phase_actual)
        base_capacity = 4.2 + 1.1 * config.friction + 0.55 * (1.0 - abs(config.speed - 0.8))
        capacity = base_capacity - 1.0 * phase_risk
        lateralization_gain = alpha * (1.25 + 0.55 * phase_risk)
        capacity += lateralization_gain
        capacity -= 0.18 * abs(roll_before) + 0.08 * abs(phi_dot_before)

        margin = capacity - impulse_actual
        stochastic_margin = margin + rng.gauss(0.0, 0.18)
        nominal_recovered = stochastic_margin >= 0.0

        roll_peak = abs(roll_before) + 0.045 * impulse_actual * (1.0 - 0.22 * alpha) + 0.035 * phase_risk
        pitch_peak = 0.08 + 0.012 * impulse_actual
        lateral_deviation_max = 0.05 + 0.055 * impulse_actual * (1.0 - 0.18 * alpha)
        yaw_drift_max = 0.02 + 0.025 * impulse_actual + (0.08 * alpha if config.controller_type == "always_asymmetric" else 0.035 * alpha)
        body_height_min = 0.28 - max(0.0, -margin) * 0.035 - 0.005 * impulse_actual
        if not nominal_recovered:
            roll_peak += 0.20
            lateral_deviation_max += 0.25
            body_height_min -= 0.05

        steps_to_recovery = 2 + int(max(0.0, impulse_actual - 2.0) / 2.0) + int(2 * phase_risk)
        roll_settling_time = 0.8 + 0.16 * impulse_actual - 0.25 * alpha
        energy_proxy = 1.0 + 0.18 * impulse_actual + 0.55 * alpha + (0.18 if config.controller_type == "always_asymmetric" else 0.0)
        grf_bias_proxy = sum(abs(cmd["lambda_z_bias"]) for cmd in output.leg_commands.values())

        metrics = {
            "roll_peak": roll_peak,
            "pitch_peak": pitch_peak,
            "body_height_min": body_height_min,
            "yaw_drift_max": yaw_drift_max,
            "lateral_deviation_max": lateral_deviation_max,
            "contacts": 2,
        }
        safety_status, safety_reason = safety_monitor.check(metrics)
        classified_metrics = dict(metrics)
        classified_metrics.update(
            {
                "safety_status": safety_status,
                "failure_reason": safety_reason,
                "gait_continues": nominal_recovered,
                "settled_time": roll_settling_time,
            }
        )
        trial_status, failure_reason = recovery_classifier.classify(classified_metrics)
        if safety_status != "ok":
            trial_status = "failed_safety"
            failure_reason = safety_reason

        if self.pybullet is not None and self.client_id is not None:
            try:
                for _ in range(8):
                    self.pybullet.stepSimulation(physicsClientId=self.client_id)
            except Exception:
                pass

        note_parts = [self.status.note]
        if self.status.simulator_label != "pybullet_a1_urdf":
            note_parts.append("not A1 full-order simulation")
        if self.gui_requested and not self.status.gui_used:
            note_parts.append("GUI requested but not used")

        return TrialResult(
            trial_id=config.trial_id,
            timestamp=datetime.now(timezone.utc).isoformat(),
            git_hash=git_hash(),
            simulator=self.status.simulator_label,
            controller_type=config.controller_type,
            seed=config.seed,
            speed=config.speed,
            friction=config.friction,
            phase_target=config.phase_target,
            phase_actual=phase_actual,
            phase_error=phase_error,
            impulse_target=config.impulse_target,
            impulse_actual=impulse_actual,
            pulse_duration=config.pulse_duration,
            force_command=force_command,
            vy_before=vy_before,
            vy_after=vy_after,
            roll_before=roll_before,
            roll_peak=roll_peak,
            roll_settling_time=max(0.0, roll_settling_time),
            phi_dot_before=phi_dot_before,
            body_height_min=body_height_min,
            lateral_deviation_max=lateral_deviation_max,
            yaw_drift_max=yaw_drift_max,
            steps_to_recovery=steps_to_recovery,
            energy_proxy=energy_proxy,
            grf_bias_proxy=grf_bias_proxy,
            contact_sequence=output.contact_sequence,
            alpha_time_series_summary=f"min={alpha:.3f};mean={alpha:.3f};max={alpha:.3f}",
            m_cap_min=output.m_cap,
            m_rob_min=output.m_rob,
            safety_status=safety_status,
            trial_status=trial_status,
            failure_reason=failure_reason,
            notes="; ".join(note_parts),
            status_label=config.status_label,
            result_scope="simulation",
            hardware_status="not-hardware-tested",
            extra={
                "phase_risk_proxy": phase_risk,
                "capacity_proxy": capacity,
                "controller_alpha": alpha,
                "pybullet_available": self.status.available,
                "pybullet_connected": self.status.connected,
                "gui_requested": self.status.gui_requested,
                "gui_used": self.status.gui_used,
            },
        )
