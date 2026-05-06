# 06 Experiment Plan

## Stage A: PyBullet Boundary Identification

Purpose:

- coarse projected-boundary exploration
- sensitivity analysis
- comparison across the three controllers
- quick pipeline verification
- extraction of representative phases for full simulation and hardware planning

Quick Stage A is pipeline verification only. Full Stage A is required before scientific claims.

## Stage B: Gazebo + ROS Controller In The Loop

Purpose:

- test the controller interface in a Gazebo/ROS loop
- move closer to the robot control stack without hardware
- verify dry-run safety topics, logging, and external force interface

No real robot communication nodes are launched.

## Stage C: Hardware Readiness Only

Purpose:

- produce a pre-hardware checklist
- define representative phases and trial order
- define safety stop criteria and logging requirements

No hardware experiment is performed in this repository state.

