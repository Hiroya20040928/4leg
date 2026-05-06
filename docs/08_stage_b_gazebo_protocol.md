# 08 Stage B Gazebo Protocol

Stage B runs controller-in-the-loop in Gazebo/ROS when ROS Noetic is available.

Launch files:

- `ros_ws/src/a1_lateral_recovery/launch/stage_b_gazebo.launch`
- `ros_ws/src/a1_lateral_recovery/launch/stage_b_gazebo_quick.launch`

Launch arguments:

- `headless`
- `paused`
- `gui`
- `controller_type`
- `trial_config`
- `log_dir`
- `use_unitree_ros`
- `use_simplified_model`
- `dry_run`

Required ROS topics:

- `/a1_lateral_recovery/controller_type`
- `/a1_lateral_recovery/estimated_phase`
- `/a1_lateral_recovery/capture_margin`
- `/a1_lateral_recovery/robust_margin`
- `/a1_lateral_recovery/lateralization_alpha`
- `/a1_lateral_recovery/estimated_impulse`
- `/a1_lateral_recovery/trial_status`
- `/a1_lateral_recovery/safety_status`
- `/a1_lateral_recovery/failure_reason`
- `/a1_lateral_recovery/phase_event`
- `/a1_lateral_recovery/debug_state`

The default launch is dry-run and simulation-only.

