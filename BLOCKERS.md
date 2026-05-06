# Blockers And Unverified Items

Last updated: 2026-04-29 JST

## Current Environment Gaps

- Host OS is Ubuntu 22.04.5 LTS, not the requested Ubuntu 20.04.
- Host Python is 3.10.12, not the requested Python 3.8.
- Host ROS Noetic and host `catkin_tools` are unavailable.
- Mitigation: Docker image `conditional-lateralization-noetic:local` was built from Ubuntu 20.04 (`ubuntu:focal`) with ROS Noetic, Gazebo 11, `gazebo_ros`, `xacro`, and catkin tooling.

## Resolved During Dry Run

- Python dependencies are installed in `.venv`.
- `build_all.sh` completed Python checks and ROS workspace build through Docker Noetic.
- Python tests passed: 7/7.
- Stage A quick completed: 120 trials in `results/stage_a_quick`.
- Stage A quick used `simulator=pybullet_a1_urdf` with GUI enabled through X11/llvmpipe.
- Stage A full proxy matrix completed: 136,080 trials in `results/stage_a_full`.
- Full proxy analysis report was generated at `reports/full_report/full_report.md`.
- Stage B generic ROS dry-run launched controller, phase, margin, safety, external-force dry-run, and trial-manager nodes in Docker.
- Stage B full-config dry-run launched all three controller types in Docker and wrote `results/stage_b_full/launch_summary.csv`.
- Unitree A1 model was fetched from `unitree_ros` commit `202c59879872d0c8d61ab20b93eaedd9ec04b144`; only `robots/a1_description` was vendored.
- Stage B A1 Gazebo quick launched `gzserver`, `gzclient`, and spawned the plugin-stripped A1 URDF successfully.
- Stage A full-order validation completed: 36 PyBullet A1 URDF controller-in-the-loop trials with GUI enabled.
- The full-order validation report passed its channel gate: foothold offset, touchdown timing shift, and GRF/link-force bias were physically injected in the simulator loop.
- Pre-hardware readiness gate was generated at `reports/prehardware_readiness/readiness_report.md`.

## Remaining Warnings

- Stage A quick/full proxy results remain proxy dynamics. Full-order evidence is provided separately in `results/stage_a_full_order_validation` and `reports/full_order_validation`.
- PyBullet reported missing inertial data for several helper links (`base`, thigh shoulder links) in the Unitree URDF import. This did not block loading, but full dynamics fidelity remains unverified.
- Stage B A1 Gazebo quick is spawn-only dry-run. Full-order controller-in-the-loop evidence is PyBullet-based, not Gazebo walking recovery.
- The full-order controller is a simple research PD trot, not Unitree production WBC. It must not be used as hardware gains without separate human review and tuning.
- Full-order validation contains zero-impulse failures in some phase/controller conditions; these are logged and should guide controller tuning, not be hidden.
- `h_imp` impulse roll moment arm remains unknown and is intentionally not treated as a confirmed physical constant.
- Full Stage A proxy matrix was run, but near-boundary bisection was not added.
- Mixed-effects statistics and bootstrap CI remain report-plan requirements for validated full-order data.
- Strict readiness gate now reports: `PRE-HARDWARE SIMULATION PACKAGE COMPLETE; HARDWARE NOT TESTED`.

## Hardware Safety Status

- No hardware connection was made.
- No Unitree UDP, LCM, SDK, ROS-to-real, or low-level command was sent.
- Stage C remains readiness-only and `not-hardware-tested`.
