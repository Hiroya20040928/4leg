# Changelog

## 0.1.0 - 2026-04-27

- Initialized repository skeleton.
- Added safety and novelty guardrails.
- Added Stage A/B/C documentation plan.
- Added Python, PyBullet, ROS/Gazebo, and analysis scaffolding.

## 0.2.0 - 2026-04-28

- Vendored Unitree A1 `a1_description` from `unitree_ros` and documented the upstream commit.
- Added plugin-stripped A1 URDF generation for simulation-only Gazebo/PyBullet dry-run use.
- Added A1 Gazebo quick launch and Docker runner with GUI-enabled `gzclient` startup.
- Updated Stage A PyBullet quick to load the A1 URDF when available.
- Re-ran build, tests, Stage A quick, quick analysis, Stage B generic dry-run, and Stage B A1 Gazebo dry-run.
- Ran Stage A full proxy matrix with 136,080 trials and generated `reports/full_report`.
- Added Stage B full-config dry-run for all three controller types.
- Added strict pre-hardware readiness gate and completion-status document.
- Added Stage A full-order A1 PyBullet controller-in-the-loop validation with physical foothold, touchdown timing, and GRF/link-force channel injection.
- Updated readiness gate to pass the former full-order/channel blockers while retaining hardware-review warnings.
