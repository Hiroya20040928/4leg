cmake_minimum_required(VERSION 3.0.2)
project(a1_lateral_recovery)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs geometry_msgs gazebo_msgs)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/controller_node.py
  scripts/phase_estimator_node.py
  scripts/margin_gate_node.py
  scripts/safety_monitor_node.py
  scripts/trial_manager_node.py
  scripts/external_force_dryrun_node.py
  scripts/gazebo_gait_scene_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
