#!/usr/bin/env python3
"""Gazebo visual scene player for A1 gait demonstrations.

This node intentionally produces a visualization scene, not a physics-valid
walking experiment. It drives the spawned A1 model pose and joint configuration
through Gazebo services so a human can inspect the symmetric gait, always
asymmetric gait, conditional switching after a lateral impulse cue, and a
long-horizon straight walking scene in the Gazebo GUI.
"""

import csv
import math
import os
import time
from datetime import datetime

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, GetModelState, SetModelConfiguration, SetModelState, SpawnModel
from geometry_msgs.msg import Pose
from std_msgs.msg import String


JOINT_NAMES = [
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
]

DIAGONAL_PHASE = {
    "FR": 0.0,
    "RL": 0.0,
    "FL": math.pi,
    "RR": math.pi,
}

SIDE_SIGN = {
    "FR": -1.0,
    "RR": -1.0,
    "FL": 1.0,
    "RL": 1.0,
}


def quaternion_from_euler(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def clamp(value, low, high):
    return max(low, min(high, value))


class GazeboGaitScene:
    def __init__(self):
        rospy.init_node("a1_gazebo_gait_scene")
        self.scenario = rospy.get_param("/a1_lateral_recovery/gazebo_scene/scenario", "conditional_impulse")
        self.duration = float(rospy.get_param("/a1_lateral_recovery/gazebo_scene/duration", 90.0))
        self.speed = float(rospy.get_param("/a1_lateral_recovery/gazebo_scene/speed", 0.8))
        self.impulse_time = float(rospy.get_param("/a1_lateral_recovery/gazebo_scene/impulse_time", 18.0))
        self.log_dir = rospy.get_param(
            "/a1_lateral_recovery/log_dir",
            "/tmp/a1_gazebo_visual_scene",
        )
        self.model_name = "a1_gazebo"
        self.marker_name = "lateral_impulse_marker"
        self.status_pub = rospy.Publisher("/a1_lateral_recovery/scene_status", String, queue_size=10)

        rospy.wait_for_service("/gazebo/set_model_state", timeout=30.0)
        rospy.wait_for_service("/gazebo/set_model_configuration", timeout=30.0)
        rospy.wait_for_service("/gazebo/get_model_state", timeout=30.0)
        rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30.0)
        rospy.wait_for_service("/gazebo/delete_model", timeout=30.0)
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.set_model_config = rospy.ServiceProxy("/gazebo/set_model_configuration", SetModelConfiguration)
        self.get_model_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)

    def wait_for_spawned_a1(self):
        deadline = time.monotonic() + 45.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                response = self.get_model_state(self.model_name, "world")
                if response.success:
                    return
            except rospy.ServiceException:
                pass
            rospy.sleep(0.10)
        raise RuntimeError("A1 model was not spawned in Gazebo before scene start")

    def alpha_at(self, t):
        if self.scenario == "symmetric":
            return 0.0
        if self.scenario in {"asymmetric", "always_asymmetric"}:
            return 1.0
        if self.scenario == "long_walk":
            return 0.0
        if self.scenario == "conditional_impulse":
            if t < self.impulse_time:
                return 0.0
            return clamp((t - self.impulse_time) / 4.0, 0.0, 1.0)
        return 0.0

    def impulse_envelope(self, t):
        if self.scenario != "conditional_impulse" or t < self.impulse_time:
            return 0.0
        return math.exp(-(t - self.impulse_time) / 3.0)

    def gait_frequency(self):
        if self.scenario == "long_walk":
            return 1.95
        return 1.55

    def joint_positions(self, t, alpha):
        omega = 2.0 * math.pi * self.gait_frequency()
        values = []
        for leg in ("FR", "FL", "RR", "RL"):
            side = SIDE_SIGN[leg]
            diagonal = 1.0 if leg in {"FR", "RL"} else -1.0
            phase = omega * t + DIAGONAL_PHASE[leg] + 0.34 * alpha * side
            lift = max(0.0, math.sin(phase))
            touchdown_advance = 0.22 * alpha * diagonal

            hip = side * (0.035 + 0.025 * math.sin(phase + 0.4))
            hip += side * alpha * (0.085 + 0.030 * math.sin(phase + 1.1))
            thigh = 0.72 + 0.26 * math.sin(phase + touchdown_advance)
            thigh += 0.07 * lift
            calf = -1.55 - 0.30 * math.sin(phase + 0.65 + touchdown_advance)
            calf -= 0.11 * lift

            values.extend(
                [
                    clamp(hip, -0.65, 0.65),
                    clamp(thigh, -0.4, 2.2),
                    clamp(calf, -2.35, -1.05),
                ]
            )
        return values

    def pose_at(self, t, alpha):
        warmup = 2.0
        moving_t = max(0.0, t - warmup)
        x = self.speed * moving_t
        y = 0.035 * alpha * math.sin(2.0 * math.pi * 0.45 * t)
        z = 0.335 + 0.010 * math.sin(2.0 * math.pi * self.gait_frequency() * t)

        impulse = self.impulse_envelope(t)
        if impulse > 0.0:
            y += 0.36 * (1.0 - math.exp(-(t - self.impulse_time) / 1.1)) * math.exp(
                -(t - self.impulse_time) / 8.0
            )

        roll = 0.015 * math.sin(2.0 * math.pi * 0.9 * t)
        roll += alpha * 0.020 * math.sin(2.0 * math.pi * 0.7 * t + 0.3)
        roll += impulse * 0.15 * math.sin(min(t - self.impulse_time, 1.4) * 2.1)
        pitch = 0.010 * math.sin(2.0 * math.pi * 0.8 * t + 0.7)
        yaw = 0.010 * alpha * math.sin(2.0 * math.pi * 0.25 * t)
        return x, y, z, roll, pitch, yaw

    def set_pose(self, x, y, z, roll, pitch, yaw):
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
        state = ModelState()
        state.model_name = self.model_name
        state.reference_frame = "world"
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = z
        state.pose.orientation.x = qx
        state.pose.orientation.y = qy
        state.pose.orientation.z = qz
        state.pose.orientation.w = qw
        state.twist.linear.x = self.speed
        self.set_model_state(state)

    def set_joints(self, values):
        self.set_model_config(self.model_name, "robot_description", JOINT_NAMES, values)

    def marker_sdf(self):
        return """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="lateral_impulse_marker">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>0.035</radius>
            <length>0.90</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>1 0 0 1</ambient>
          <diffuse>1 0 0 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

    def spawn_or_move_marker(self, t, x, y):
        visible = self.scenario == "conditional_impulse" and self.impulse_time <= t <= self.impulse_time + 5.0
        if not visible:
            self.move_marker(-1000.0, -1000.0, -1000.0)
            return
        if not hasattr(self, "_marker_spawned"):
            pose = Pose()
            pose.position.x = x
            pose.position.y = y - 0.65
            pose.position.z = 0.48
            qx, qy, qz, qw = quaternion_from_euler(math.pi / 2.0, 0.0, 0.0)
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            self.spawn_model(self.marker_name, self.marker_sdf(), "", pose, "world")
            self._marker_spawned = True
        self.move_marker(x, y - 0.65, 0.48)

    def move_marker(self, x, y, z):
        if not hasattr(self, "_marker_spawned"):
            return
        qx, qy, qz, qw = quaternion_from_euler(math.pi / 2.0, 0.0, 0.0)
        state = ModelState()
        state.model_name = self.marker_name
        state.reference_frame = "world"
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = z
        state.pose.orientation.x = qx
        state.pose.orientation.y = qy
        state.pose.orientation.z = qz
        state.pose.orientation.w = qw
        self.set_model_state(state)

    def write_status(self, status, elapsed, final_x):
        os.makedirs(self.log_dir, exist_ok=True)
        path = os.path.join(self.log_dir, "gazebo_visual_scene_status.csv")
        exists = os.path.exists(path)
        with open(path, "a", newline="") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "timestamp",
                    "scenario",
                    "duration_s",
                    "speed_mps",
                    "elapsed_wall_s",
                    "final_x_m",
                    "trial_status",
                    "notes",
                ],
            )
            if not exists:
                writer.writeheader()
            writer.writerow(
                {
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "scenario": self.scenario,
                    "duration_s": f"{self.duration:.3f}",
                    "speed_mps": f"{self.speed:.3f}",
                    "elapsed_wall_s": f"{elapsed:.3f}",
                    "final_x_m": f"{final_x:.3f}",
                    "trial_status": status,
                    "notes": "gazebo visual scene only; kinematic pose/joint playback, not physics validation",
                }
            )

    def run(self):
        self.wait_for_spawned_a1()
        rospy.loginfo(
            "starting gazebo visual scene scenario=%s duration=%.1fs speed=%.2fm/s",
            self.scenario,
            self.duration,
            self.speed,
        )
        self.write_status("started", 0.0, 0.0)
        start = time.monotonic()
        rate = rospy.Rate(24.0)
        final_x = 0.0
        while not rospy.is_shutdown():
            t = time.monotonic() - start
            if t > self.duration:
                break
            alpha = self.alpha_at(t)
            x, y, z, roll, pitch, yaw = self.pose_at(t, alpha)
            final_x = x
            try:
                self.set_pose(x, y, z, roll, pitch, yaw)
                self.set_joints(self.joint_positions(t, alpha))
                self.spawn_or_move_marker(t, x, y)
            except rospy.ServiceException as exc:
                rospy.logwarn("Gazebo service call failed: %s", exc)
            self.status_pub.publish(
                String(
                    "scenario={} t={:.1f}/{:.1f} alpha={:.2f} x={:.2f}".format(
                        self.scenario, t, self.duration, alpha, x
                    )
                )
            )
            rate.sleep()
        elapsed = time.monotonic() - start
        self.write_status("visual_scene_completed", elapsed, final_x)
        rospy.loginfo("completed gazebo visual scene scenario=%s elapsed=%.1fs final_x=%.2fm", self.scenario, elapsed, final_x)


if __name__ == "__main__":
    try:
        GazeboGaitScene().run()
    except rospy.ROSInterruptException:
        pass
