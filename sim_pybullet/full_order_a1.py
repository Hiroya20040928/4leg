from __future__ import annotations

import json
import math
import os
import tempfile
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Dict, Iterable, Mapping

import yaml

from controllers import LEGS, make_controller


ROOT = Path(__file__).resolve().parents[1]

LEG_JOINTS = {
    "FR": ("FR_hip_joint", "FR_thigh_joint", "FR_calf_joint"),
    "FL": ("FL_hip_joint", "FL_thigh_joint", "FL_calf_joint"),
    "RR": ("RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"),
    "RL": ("RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"),
}
FOOT_LINKS = {"FR": "FR_foot", "FL": "FL_foot", "RR": "RR_foot", "RL": "RL_foot"}
NOMINAL_FOOT = {
    "FL": (0.18, 0.13, -0.285),
    "FR": (0.18, -0.13, -0.285),
    "RL": (-0.18, 0.13, -0.285),
    "RR": (-0.18, -0.13, -0.285),
}
DIAGONAL_A = {"FL", "RR"}


def load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def smoothstep(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def rotate_yaw(v: tuple[float, float, float], yaw: float) -> tuple[float, float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    x, y, z = v
    return (c * x - s * y, s * x + c * y, z)


@dataclass
class FullOrderTrial:
    trial_id: str
    controller_type: str
    seed: int
    phase_target: float
    impulse_target: float
    speed: float = 0.35
    friction: float = 0.8
    duration: float = 3.2
    push_time: float = 1.0
    pulse_duration: float = 0.02


class A1FullOrderPyBullet:
    """Full-order A1 URDF controller-in-the-loop validation.

    This is still simulation-only and not hardware-tested. It is intended to
    validate that the three lateralization channels are physically injected into
    a multi-link A1 PyBullet simulation, not to claim Unitree's production WBC.
    """

    def __init__(self, gui: bool = True, timestep: float = 1.0 / 240.0):
        import pybullet as p

        self.p = p
        self.timestep = timestep
        self.gui_requested = gui
        self.gui_used = bool(gui and os.environ.get("DISPLAY"))
        self.client = p.connect(p.GUI if self.gui_used else p.DIRECT)
        p.setTimeStep(self.timestep, physicsClientId=self.client)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=self.client)
        p.setPhysicsEngineParameter(numSolverIterations=80, physicsClientId=self.client)
        self.robot = -1
        self.plane = -1
        self.joint_name_to_index: dict[str, int] = {}
        self.revolute_joint_indices: list[int] = []
        self.revolute_name_to_order: dict[str, int] = {}
        self.foot_link_indices: dict[str, int] = {}
        self._temporary_urdf_path: str | None = None

    def close(self) -> None:
        try:
            self.p.disconnect(self.client)
        finally:
            if self._temporary_urdf_path:
                try:
                    os.unlink(self._temporary_urdf_path)
                except OSError:
                    pass

    def _prepare_urdf(self) -> str:
        a1_root = ROOT / "ros_ws/src/a1_description"
        source = a1_root / "urdf/a1_sim_no_plugins.urdf"
        text = source.read_text(encoding="utf-8")
        text = text.replace("package://a1_description/", f"{a1_root.as_posix()}/")
        with tempfile.NamedTemporaryFile("w", suffix="_a1_full_order.urdf", delete=False, encoding="utf-8") as f:
            f.write(text)
            self._temporary_urdf_path = f.name
        return self._temporary_urdf_path

    def reset(self, friction: float) -> None:
        p = self.p
        p.resetSimulation(physicsClientId=self.client)
        p.setTimeStep(self.timestep, physicsClientId=self.client)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=self.client)
        plane_shape = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=self.client)
        self.plane = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=plane_shape, physicsClientId=self.client)
        p.changeDynamics(self.plane, -1, lateralFriction=friction, spinningFriction=0.02, rollingFriction=0.02, physicsClientId=self.client)
        self.robot = p.loadURDF(
            self._prepare_urdf(),
            basePosition=[0.0, 0.0, 0.34],
            baseOrientation=p.getQuaternionFromEuler([0.0, 0.0, 0.0]),
            useFixedBase=False,
            flags=p.URDF_USE_INERTIA_FROM_FILE,
            physicsClientId=self.client,
        )
        self._index_model()
        for leg, link in self.foot_link_indices.items():
            p.changeDynamics(self.robot, link, lateralFriction=friction, spinningFriction=0.03, rollingFriction=0.03, physicsClientId=self.client)
        self._set_nominal_pose()

    def _index_model(self) -> None:
        self.joint_name_to_index.clear()
        self.revolute_joint_indices.clear()
        self.revolute_name_to_order.clear()
        self.foot_link_indices.clear()
        order = 0
        for i in range(self.p.getNumJoints(self.robot, physicsClientId=self.client)):
            info = self.p.getJointInfo(self.robot, i, physicsClientId=self.client)
            name = info[1].decode()
            link = info[12].decode()
            self.joint_name_to_index[name] = i
            if info[2] == self.p.JOINT_REVOLUTE:
                self.revolute_joint_indices.append(i)
                self.revolute_name_to_order[name] = order
                order += 1
            for leg, foot_name in FOOT_LINKS.items():
                if link == foot_name:
                    self.foot_link_indices[leg] = i

    def _set_nominal_pose(self) -> None:
        nominal = {
            "FR_hip_joint": 0.0,
            "FR_thigh_joint": 0.85,
            "FR_calf_joint": -1.65,
            "FL_hip_joint": 0.0,
            "FL_thigh_joint": 0.85,
            "FL_calf_joint": -1.65,
            "RR_hip_joint": 0.0,
            "RR_thigh_joint": 0.85,
            "RR_calf_joint": -1.65,
            "RL_hip_joint": 0.0,
            "RL_thigh_joint": 0.85,
            "RL_calf_joint": -1.65,
        }
        for joint, q in nominal.items():
            self.p.resetJointState(self.robot, self.joint_name_to_index[joint], q, targetVelocity=0.0, physicsClientId=self.client)
        for _ in range(240):
            self._send_joint_targets(nominal, force_scale=0.65)
            self.p.stepSimulation(physicsClientId=self.client)

    def _send_joint_targets(self, targets: Mapping[str, float], force_scale: float = 1.0) -> None:
        indices = []
        positions = []
        forces = []
        for name, value in targets.items():
            indices.append(self.joint_name_to_index[name])
            positions.append(float(value))
            forces.append(33.5 * force_scale)
        self.p.setJointMotorControlArray(
            self.robot,
            indices,
            self.p.POSITION_CONTROL,
            targetPositions=positions,
            forces=forces,
            positionGains=[0.45] * len(indices),
            velocityGains=[0.03] * len(indices),
            physicsClientId=self.client,
        )

    def _leg_cycle(self, leg: str, sigma: float, timing_shift: float) -> tuple[bool, float]:
        phase = (sigma + (0.0 if leg in DIAGONAL_A else 0.5) + timing_shift) % 1.0
        stance = phase < 0.5
        local = phase / 0.5 if stance else (phase - 0.5) / 0.5
        return stance, local

    def _foot_target_world(
        self,
        leg: str,
        sigma: float,
        speed: float,
        foot_offset_y: float,
        touchdown_advance: float,
        gait_ramp: float,
        timing_shift_scale: float,
        timing_shift_limit: float,
    ) -> tuple[float, float, float]:
        base_pos, base_orn = self.p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        yaw = self.p.getEulerFromQuaternion(base_orn)[2]
        # Touchdown advance is implemented as a real gait phase shift for the
        # affected leg. Positive values make the leg reach stance earlier.
        gait_ramp = max(0.0, min(1.0, gait_ramp))
        limit = abs(float(timing_shift_limit))
        timing_shift = gait_ramp * max(-limit, min(limit, touchdown_advance * float(timing_shift_scale)))
        stance, local = self._leg_cycle(leg, sigma, timing_shift)
        step_length = max(0.04, min(0.11, speed / 3.8))
        x0, y0, z0 = NOMINAL_FOOT[leg]
        if stance:
            x_offset = gait_ramp * (0.5 * step_length - step_length * local)
            z = z0
        else:
            s = smoothstep(local)
            x_offset = gait_ramp * (-0.5 * step_length + step_length * s)
            z = z0 + gait_ramp * 0.055 * math.sin(math.pi * local)
        local_target = (x0 + x_offset, y0 + gait_ramp * foot_offset_y, z)
        rotated = rotate_yaw(local_target, yaw)
        return (base_pos[0] + rotated[0], base_pos[1] + rotated[1], base_pos[2] + rotated[2])

    def _ik_targets(self, foot_targets: Mapping[str, tuple[float, float, float]]) -> dict[str, float]:
        targets: dict[str, float] = {}
        for leg, target in foot_targets.items():
            q = self.p.calculateInverseKinematics(
                self.robot,
                self.foot_link_indices[leg],
                target,
                maxNumIterations=40,
                residualThreshold=1e-4,
                physicsClientId=self.client,
            )
            for joint_name in LEG_JOINTS[leg]:
                order = self.revolute_name_to_order[joint_name]
                targets[joint_name] = float(q[order])
        return targets

    def _base_state(self) -> dict:
        pos, orn = self.p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        lin, ang = self.p.getBaseVelocity(self.robot, physicsClientId=self.client)
        roll, pitch, yaw = self.p.getEulerFromQuaternion(orn)
        return {
            "pos": pos,
            "orn": orn,
            "lin": lin,
            "ang": ang,
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
            "height": pos[2],
        }

    def _contacts_by_leg(self) -> dict[str, float]:
        contacts = {leg: 0.0 for leg in LEGS}
        points = self.p.getContactPoints(bodyA=self.robot, bodyB=self.plane, physicsClientId=self.client)
        link_to_leg = {idx: leg for leg, idx in self.foot_link_indices.items()}
        for point in points:
            leg = link_to_leg.get(point[3])
            if leg:
                contacts[leg] += float(point[9])
        return contacts

    def _foot_positions(self) -> dict[str, tuple[float, float, float]]:
        return {
            leg: tuple(self.p.getLinkState(self.robot, idx, computeForwardKinematics=True, physicsClientId=self.client)[0])
            for leg, idx in self.foot_link_indices.items()
        }

    def run_trial(
        self,
        trial: FullOrderTrial,
        controller_params: Mapping,
        boundary_params: Mapping,
        frame_callback: Callable[["A1FullOrderPyBullet", int, float, Mapping[str, object]], None] | None = None,
        realtime: bool = False,
    ) -> dict:
        self.reset(trial.friction)
        controller = make_controller(trial.controller_type, controller_params, boundary_params)
        freq = float(controller_params.get("nominal_trot_frequency", 2.0))
        vertical_force_scale = float(controller_params.get("vertical_force_scale_pybullet", 95.0))
        lateral_force_scale = float(controller_params.get("lateral_force_scale_pybullet", 140.0))
        timing_shift_scale = float(controller_params.get("timing_shift_scale", 2.5))
        timing_shift_limit = float(controller_params.get("timing_shift_limit", 0.12))
        cost_weights = dict(controller_params.get("cost_weights", {}) or {})
        push_force = trial.impulse_target / max(trial.pulse_duration, self.timestep)
        push_end = trial.push_time + trial.pulse_duration
        phase_offset = (trial.phase_target - trial.push_time * freq) % 1.0

        roll_peak = 0.0
        pitch_peak = 0.0
        height_min = 9.0
        lateral_dev_max = 0.0
        yaw_drift_max = 0.0
        alpha_values: list[float] = []
        m_cap_values: list[float] = []
        m_rob_values: list[float] = []
        energy = 0.0
        roll_sq = 0.0
        pitch_sq = 0.0
        roll_settling_time: float | None = None
        pitch_settling_time: float | None = None
        max_roll_rate = 0.0
        max_pitch_rate = 0.0
        vy_peak_after_push = 0.0
        time_to_vy_small: float | None = None
        grf_bias_force_abs = 0.0
        lateral_force_abs = 0.0
        foot_offset_cmd_max = 0.0
        foot_offset_cmd_integral = 0.0
        touchdown_shift_cmd_max = 0.0
        touchdown_shift_cmd_integral = 0.0
        measured_foot_y_offset_max = 0.0
        contact_normal_left = 0.0
        contact_normal_right = 0.0
        stance_times = {leg: 0.0 for leg in LEGS}
        foot_clearance_min = 9.0
        contact_switches = 0
        last_contact_signature = None
        safety_status = "ok"
        failure_reason = "none"
        fall_time_or_none: float | None = None
        push_applied = False
        final_state: dict | None = None
        channel_flags = {
            "foot": True,
            "touchdown": True,
            "load": True,
            "lateral_force": True,
        }

        steps = int(trial.duration / self.timestep)
        for step in range(steps):
            t = step * self.timestep
            sigma = (t * freq + phase_offset) % 1.0
            state = self._base_state()
            jy_hat = trial.impulse_target if t >= trial.push_time else 0.0
            output = controller.compute(sigma, jy_hat, state["lin"][1], state["roll"], state["ang"][0])
            gait_ramp = smoothstep(min(1.0, t / max(0.75, trial.push_time * 0.75)))
            alpha_values.append(output.alpha)
            m_cap_values.append(output.m_cap)
            m_rob_values.append(output.m_rob)

            foot_targets = {}
            for leg in LEGS:
                cmd = output.leg_commands[leg]
                channel_flags = output.channel_flags or channel_flags
                foot_offset_cmd_max = max(foot_offset_cmd_max, abs(float(cmd["foot_offset_y"])))
                touchdown_shift_cmd_max = max(touchdown_shift_cmd_max, abs(float(cmd["touchdown_advance"])))
                foot_offset_cmd_integral += abs(float(cmd["foot_offset_y"])) * self.timestep
                touchdown_shift_cmd_integral += abs(float(cmd["touchdown_advance"])) * self.timestep
                foot_targets[leg] = self._foot_target_world(
                    leg,
                    sigma,
                    trial.speed,
                    float(cmd["foot_offset_y"]),
                    float(cmd["touchdown_advance"]),
                    gait_ramp,
                    timing_shift_scale,
                    timing_shift_limit,
                )
            self._send_joint_targets(self._ik_targets(foot_targets))

            # GRF/lateral bias channel is realized as a simulation-only link
            # force on currently stance/contact legs. This is a full-order force
            # interaction in PyBullet, but it is not a hardware WBC sender.
            for leg in LEGS:
                cmd = output.leg_commands[leg]
                if abs(cmd["lambda_z_bias"]) > 0 or abs(cmd["f_y_bias"]) > 0:
                    link = self.foot_link_indices[leg]
                    fz = float(cmd["lambda_z_bias"]) * vertical_force_scale
                    fy = float(cmd["f_y_bias"]) * lateral_force_scale
                    if fz or fy:
                        self.p.applyExternalForce(
                            self.robot,
                            link,
                            [0.0, fy, fz],
                            [0.0, 0.0, 0.0],
                            self.p.LINK_FRAME,
                            physicsClientId=self.client,
                        )
                        grf_bias_force_abs += abs(fz) * self.timestep
                        lateral_force_abs += abs(fy) * self.timestep

            if trial.push_time <= t < push_end and trial.impulse_target > 0:
                self.p.applyExternalForce(
                    self.robot,
                    -1,
                    [0.0, push_force, 0.0],
                    [0.0, 0.0, 0.0],
                    self.p.WORLD_FRAME,
                    physicsClientId=self.client,
                )
                push_applied = True

            self.p.stepSimulation(physicsClientId=self.client)
            state = self._base_state()
            final_state = state
            roll_peak = max(roll_peak, abs(state["roll"]))
            pitch_peak = max(pitch_peak, abs(state["pitch"]))
            roll_sq += float(state["roll"]) ** 2 * self.timestep
            pitch_sq += float(state["pitch"]) ** 2 * self.timestep
            max_roll_rate = max(max_roll_rate, abs(float(state["ang"][0])))
            max_pitch_rate = max(max_pitch_rate, abs(float(state["ang"][1])))
            if t >= push_end:
                vy_peak_after_push = max(vy_peak_after_push, abs(float(state["lin"][1])))
                if time_to_vy_small is None and abs(float(state["lin"][1])) < 0.05:
                    time_to_vy_small = t - push_end
                if roll_settling_time is None and abs(float(state["roll"])) < 0.05:
                    roll_settling_time = t - push_end
                if pitch_settling_time is None and abs(float(state["pitch"])) < 0.05:
                    pitch_settling_time = t - push_end
            height_min = min(height_min, state["height"])
            lateral_dev_max = max(lateral_dev_max, abs(state["pos"][1]))
            yaw_drift_max = max(yaw_drift_max, abs(state["yaw"]))
            foot_positions = self._foot_positions()
            for leg, pos in foot_positions.items():
                measured_foot_y_offset_max = max(measured_foot_y_offset_max, abs(pos[1] - NOMINAL_FOOT[leg][1] - state["pos"][1]))
                foot_clearance_min = min(foot_clearance_min, float(pos[2]))
            contacts = self._contacts_by_leg()
            for leg, normal in contacts.items():
                if normal > 0.5:
                    stance_times[leg] += self.timestep
            contact_normal_left += (contacts["FL"] + contacts["RL"]) * self.timestep
            contact_normal_right += (contacts["FR"] + contacts["RR"]) * self.timestep
            signature = tuple(leg for leg in LEGS if contacts[leg] > 0.5)
            if signature != last_contact_signature:
                contact_switches += 1
                last_contact_signature = signature
            for joint_index in self.revolute_joint_indices:
                js = self.p.getJointState(self.robot, joint_index, physicsClientId=self.client)
                energy += abs(float(js[3]) * float(js[1])) * self.timestep

            if frame_callback is not None:
                frame_callback(self, step, t, state)
            if realtime and self.gui_used:
                time.sleep(self.timestep)

            if not math.isfinite(state["height"]) or state["height"] < 0.12:
                safety_status = "violation"
                failure_reason = "body_height_low"
                fall_time_or_none = t
                break
            if abs(state["roll"]) > 0.75:
                safety_status = "violation"
                failure_reason = "roll_limit"
                fall_time_or_none = t
                break
            if abs(state["pitch"]) > 0.75:
                safety_status = "violation"
                failure_reason = "pitch_limit"
                fall_time_or_none = t
                break

        final_state = final_state or self._base_state()
        elapsed = max(self.timestep, (step + 1) * self.timestep if "step" in locals() else trial.duration)
        alpha_mean = sum(alpha_values) / len(alpha_values)
        alpha_integral = sum(alpha_values) * self.timestep
        roll_rms = math.sqrt(roll_sq / elapsed)
        pitch_rms = math.sqrt(pitch_sq / elapsed)
        duty_factor_left = 0.5 * (stance_times["FL"] + stance_times["RL"]) / elapsed
        duty_factor_right = 0.5 * (stance_times["FR"] + stance_times["RR"]) / elapsed
        diagonal_a = stance_times["FL"] + stance_times["RR"]
        diagonal_b = stance_times["FR"] + stance_times["RL"]
        diagonal_phase_error_proxy = abs(diagonal_a - diagonal_b) / max(elapsed, self.timestep)
        gait_period_cv_proxy = 1.0 / max(contact_switches, 1)
        load_bias_symmetry_error = abs(contact_normal_left - contact_normal_right)
        final_lateral_error = float(final_state["pos"][1])
        vy_final = float(final_state["lin"][1])
        command_integral = foot_offset_cmd_integral + touchdown_shift_cmd_integral + grf_bias_force_abs / max(vertical_force_scale, 1e-9) + lateral_force_abs / max(lateral_force_scale, 1e-9)
        recovered = (
            safety_status == "ok"
            and height_min > 0.16
            and roll_peak < 0.65
            and pitch_peak < 0.65
            and lateral_dev_max < 0.85
            and contact_switches >= 3
        )
        trial_status = "recovered" if recovered else ("failed_safety" if safety_status != "ok" else "failed")
        if trial_status == "failed" and failure_reason == "none":
            failure_reason = "gait_not_continuing" if contact_switches < 3 else "recovery_limits_not_met"
        nominal_penalty = 0.0
        if trial.impulse_target == 0.0:
            nominal_penalty = abs(final_lateral_error) + yaw_drift_max + 0.05 * alpha_integral
        cost_score = (
            float(cost_weights.get("fail", 20.0)) * (0.0 if recovered else 1.0)
            + float(cost_weights.get("roll", 2.0)) * roll_peak
            + float(cost_weights.get("pitch", 1.0)) * pitch_peak
            + float(cost_weights.get("lateral", 2.0)) * lateral_dev_max
            + float(cost_weights.get("yaw", 1.0)) * yaw_drift_max
            + float(cost_weights.get("energy", 0.05)) * energy
            + float(cost_weights.get("alpha", 0.2)) * alpha_integral
            + float(cost_weights.get("command", 0.5)) * command_integral
            + float(cost_weights.get("nominal", 5.0)) * nominal_penalty
        )
        robustness_score = (1.0 if recovered else 0.0) + max(-1.0, min(1.0, min(m_rob_values) / 5.0)) - 0.1 * cost_score

        row = {
            "trial_id": trial.trial_id,
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "status_label": "full_order_validation",
            "result_scope": "simulation",
            "hardware_status": "not-hardware-tested",
            "simulator": "pybullet_a1_full_order_controller_in_loop",
            "controller_type": trial.controller_type,
            "seed": trial.seed,
            "speed": trial.speed,
            "friction": trial.friction,
            "phase_target": trial.phase_target,
            "impulse_target": trial.impulse_target,
            "impulse_actual": trial.impulse_target if push_applied or trial.impulse_target == 0 else 0.0,
            "pulse_duration": trial.pulse_duration,
            "force_command": push_force if trial.impulse_target else 0.0,
            "lateral_impulse_actual": trial.impulse_target if push_applied or trial.impulse_target == 0 else 0.0,
            "roll_peak": roll_peak,
            "pitch_peak": pitch_peak,
            "roll_rms": roll_rms,
            "pitch_rms": pitch_rms,
            "roll_settling_time": "" if roll_settling_time is None else roll_settling_time,
            "pitch_settling_time": "" if pitch_settling_time is None else pitch_settling_time,
            "max_roll_rate": max_roll_rate,
            "max_pitch_rate": max_pitch_rate,
            "body_height_min": height_min,
            "lateral_deviation_max": lateral_dev_max,
            "final_lateral_error": final_lateral_error,
            "vy_peak_after_push": vy_peak_after_push,
            "vy_final": vy_final,
            "time_to_vy_small": "" if time_to_vy_small is None else time_to_vy_small,
            "yaw_drift_max": yaw_drift_max,
            "final_x": final_state["pos"][0],
            "final_y": final_state["pos"][1],
            "final_height": final_state["height"],
            "contact_switches": contact_switches,
            "fall_time_or_none": "" if fall_time_or_none is None else fall_time_or_none,
            "energy_proxy": energy,
            "alpha_mean": alpha_mean,
            "alpha_max": max(alpha_values),
            "alpha_integral": alpha_integral,
            "alpha_time_series_summary": f"min={min(alpha_values):.3f};mean={sum(alpha_values)/len(alpha_values):.3f};max={max(alpha_values):.3f}",
            "m_cap_min": min(m_cap_values),
            "m_rob_min": min(m_rob_values),
            "foot_offset_cmd_max": foot_offset_cmd_max,
            "foot_offset_cmd_integral": foot_offset_cmd_integral,
            "touchdown_advance_cmd_max": touchdown_shift_cmd_max,
            "touchdown_advance_cmd_integral": touchdown_shift_cmd_integral,
            "grf_bias_force_abs": grf_bias_force_abs,
            "lateral_force_abs": lateral_force_abs,
            "measured_foot_y_offset_max": measured_foot_y_offset_max,
            "contact_normal_left_impulse": contact_normal_left,
            "contact_normal_right_impulse": contact_normal_right,
            "load_bias_symmetry_error": load_bias_symmetry_error,
            "duty_factor_left": duty_factor_left,
            "duty_factor_right": duty_factor_right,
            "diagonal_phase_error_proxy": diagonal_phase_error_proxy,
            "gait_period_cv_proxy": gait_period_cv_proxy,
            "foot_clearance_min": foot_clearance_min,
            "stance_time_FL": stance_times["FL"],
            "stance_time_FR": stance_times["FR"],
            "stance_time_RL": stance_times["RL"],
            "stance_time_RR": stance_times["RR"],
            "nominal_lateral_drift_without_push": abs(final_lateral_error) if trial.impulse_target == 0.0 else 0.0,
            "asymmetry_usage_without_push": alpha_integral if trial.impulse_target == 0.0 else 0.0,
            "recovery_margin_proxy": min(m_rob_values),
            "robustness_score": robustness_score,
            "cost_score": cost_score,
            "enable_foot_offset_channel": channel_flags.get("foot", True),
            "enable_touchdown_advance_channel": channel_flags.get("touchdown", True),
            "enable_load_bias_channel": channel_flags.get("load", True),
            "enable_lateral_force_channel": channel_flags.get("lateral_force", True),
            "safety_status": safety_status,
            "trial_status": trial_status,
            "failure_reason": failure_reason,
            "gui_requested": self.gui_requested,
            "gui_used": self.gui_used,
            "notes": "full-order A1 URDF PyBullet PD trot; simulation-only; no hardware communication",
        }
        return row


def write_rows(output_dir: Path, rows: Iterable[Mapping[str, object]]) -> None:
    rows = list(rows)
    output_dir.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = sorted({k for row in rows for k in row.keys()})
    import csv

    with (output_dir / "trials.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    with (output_dir / "trials.jsonl").open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(dict(row), ensure_ascii=False) + "\n")


def default_configs() -> tuple[dict, dict]:
    cfg_dir = ROOT / "ros_ws/src/a1_lateral_recovery/config"
    return load_yaml(cfg_dir / "controller_params.yaml"), load_yaml(cfg_dir / "boundary_params.yaml")
