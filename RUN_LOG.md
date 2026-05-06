# Run Log

## 2026-04-27 Initial Environment Check

Commands run:

```bash
pwd
git rev-parse --show-toplevel
lsb_release -a
python3 --version
printf DISPLAY/WAYLAND_DISPLAY
source /opt/ros/noetic/setup.bash 2>/dev/null; rosversion -d
gazebo --version
cmake --version
catkin --version
g++ --version
pip3 --version
python3 -c "import numpy, scipy, sklearn, matplotlib, pandas, yaml, pybullet"
git init
```

Initial findings:

- Parent directory was not a Git repository.
- Repository initialized at `conditional_lateralization_a1`.
- OS/Python differ from requested Ubuntu 20.04/Python 3.8.
- ROS Noetic and catkin tools were not found.
- Gazebo 11 is available.
- GUI environment variables are present.

## 2026-04-27 Implementation And Quick Run

Commands run:

```bash
python3 -m pip install --user -r requirements.txt
python3 -m pip install --user 'numpy==1.24.4'
bash scripts/build_all.sh
bash scripts/run_tests.sh
bash scripts/run_stage_a_quick.sh
bash scripts/analyze_quick_results.sh
bash scripts/run_stage_b_gazebo_quick.sh
```

Results:

- Python dependencies became importable after pinning NumPy to 1.24.4.
- `build_all.sh` passed Python compile checks and skipped ROS build because Noetic/catkin are unavailable.
- `run_tests.sh`: 7 tests passed.
- Stage A quick: 120 trials generated in `results/stage_a_quick`.
- PyBullet GUI was used through X11/llvmpipe.
- Stage A simulator label: `pybullet_simple_quadruped`.
- quick analysis generated `reports/quick_report/quick_report.md` and figures.
- Stage B Gazebo quick was initially not run because host ROS Noetic/roslaunch were unavailable.


## 2026-04-27T21:15:11+09:00 Stage B Gazebo quick via Docker

- Host ROS Noetic was unavailable.
- Docker image `conditional-lateralization-noetic:local` was used for ROS Noetic dry-run.
- Launch was dry-run only and did not start hardware communication.

## 2026-04-27 Full Dry Run Completion

Additional commands run:

```bash
bash scripts/setup_local_venv.sh
bash scripts/docker_build_noetic.sh
source .venv/bin/activate
bash scripts/build_all.sh
bash scripts/run_tests.sh
bash scripts/run_stage_a_quick.sh
bash scripts/analyze_quick_results.sh
bash scripts/run_stage_b_gazebo_quick.sh
```

Results:

- `.venv` was created and Python dependencies were installed there.
- `pypdf` extracted the attached PDF: 15 pages, 27,952 text characters.
- Docker image `conditional-lateralization-noetic:local` was built from `ubuntu:focal`.
- `build_all.sh` completed Python compile and ROS workspace build through Docker Noetic.
- `run_tests.sh`: 7 tests passed.
- Stage A quick completed with 120 trials and PyBullet GUI visible through X11/llvmpipe.
- quick analysis regenerated `reports/quick_report`.
- Stage B quick dry-run launched ROS Noetic nodes in Docker and wrote `results/stage_b_quick/dryrun_status.csv`.
- Hardware status remains `not-hardware-tested`; no Unitree communication was performed.

## 2026-04-27T21:17:03+09:00 Stage B Gazebo quick via Docker

- Host ROS Noetic was unavailable.
- Docker image `conditional-lateralization-noetic:local` was used for ROS Noetic dry-run.
- Launch was dry-run only and did not start hardware communication.

## 2026-04-27 A1 Model Fetch

Commands run:

```bash
git -C /home/hiroya0928/unitree_a1_lab/third_party/unitree_ros fetch origin
git -C /home/hiroya0928/unitree_a1_lab/third_party/unitree_ros pull --ff-only
cp -a /home/hiroya0928/unitree_a1_lab/third_party/unitree_ros/robots/a1_description ros_ws/src/a1_description
python3 scripts/make_a1_sim_urdf.py --input ros_ws/src/a1_description/urdf/a1.urdf --output ros_ws/src/a1_description/urdf/a1_sim_no_plugins.urdf
```

Results:

- Unitree `unitree_ros` advanced to commit `202c59879872d0c8d61ab20b93eaedd9ec04b144`.
- Only `robots/a1_description` was vendored into this repository.
- Hardware-facing packages, ROS-to-real bridges, SDK senders, and Unitree controller launches were not imported.
- The generated `a1_sim_no_plugins.urdf` is for Gazebo spawn-only dry-run and remains `not-hardware-tested`.

## 2026-04-28T01:21:15+09:00 Stage B Gazebo quick via Docker

- Host ROS Noetic was unavailable.
- Docker image `conditional-lateralization-noetic:local` was used for ROS Noetic dry-run.
- Launch was dry-run only and did not start hardware communication.

## 2026-04-28 Continuation: A1 URDF/Gazebo Completion

Commands run:

```bash
docker image inspect conditional-lateralization-noetic:local --format '{{.Id}} {{.Created}} {{.Size}}'
docker run --rm --entrypoint /bin/bash conditional-lateralization-noetic:local -lc 'source /opt/ros/noetic/setup.bash; for c in gazebo gzserver roslaunch; do command -v "$c"; done; rospack find gazebo_ros'
bash scripts/build_all.sh
source .venv/bin/activate
bash scripts/run_tests.sh
bash scripts/run_stage_a_quick.sh
bash scripts/analyze_quick_results.sh
bash scripts/run_stage_b_gazebo_quick.sh
bash scripts/run_stage_b_a1_gazebo_quick.sh
```

Results:

- Docker image `conditional-lateralization-noetic:local` contains `gazebo`, `gzserver`, `roslaunch`, and `gazebo_ros`.
- `build_all.sh` completed through Docker Noetic with packages `a1_lateral_recovery` and `a1_description`.
- Python tests passed: 7/7.
- Stage A quick completed with 120 trials and `simulator=pybullet_a1_urdf`; PyBullet GUI was used through X11/llvmpipe.
- Quick analysis regenerated `reports/quick_report`.
- Stage B generic dry-run launched all ROS scaffolding nodes in Docker.
- Stage B A1 Gazebo quick launched `gzserver`, `gzclient`, spawned the generated plugin-stripped A1 URDF, and exited by expected timeout after startup.
- ROS dry-run nodes were updated to treat shutdown interrupts as normal timeout shutdowns.
- No hardware communication was performed.

## 2026-04-28 Highest-Completeness Dry-Run Push

Commands run:

```bash
source .venv/bin/activate
A1_SHOW_GUI=0 bash scripts/run_stage_a_full.sh
bash scripts/analyze_full_results.sh
bash scripts/run_stage_b_gazebo_full.sh
bash scripts/run_stage_b_a1_gazebo_quick.sh
bash scripts/run_prehardware_readiness_gate.sh
bash scripts/run_tests.sh
```

Results:

- Stage A full proxy matrix completed with 136,080 trials and `simulator=pybullet_a1_urdf`.
- Full analysis report generated at `reports/full_report/full_report.md`.
- Stage B full-config dry-run launched `symmetric`, `always_asymmetric`, and `conditional` controller nodes in Docker Noetic.
- A1 Gazebo spawn dry-run re-ran successfully and wrote `results/stage_b_quick/a1_gazebo_spawn_status.csv`.
- Pre-hardware readiness gate wrote `reports/prehardware_readiness/readiness_report.md`.
- Gate result: pipeline artifacts pass, but the strict scientific claim "only hardware remains" fails because validated full-order A1 walking evidence and physical realization of all lateralization channels are still absent.

## 2026-04-29 Full-Order Blocker Resolution

Commands run:

```bash
source .venv/bin/activate
A1_FULL_ORDER_GUI=1 bash scripts/run_stage_a_full_order_validation.sh
bash scripts/analyze_full_order_validation.sh
bash scripts/run_prehardware_readiness_gate.sh
```

Results:

- Stage A full-order A1 PyBullet validation completed with 36 controller-in-the-loop trials.
- PyBullet GUI was used through X11/llvmpipe.
- The validation report passed all channel checks: lateral foothold offset, touchdown timing shift, GRF/link-force bias, and contact dynamics.
- The readiness gate now reports `PRE-HARDWARE SIMULATION PACKAGE COMPLETE; HARDWARE NOT TESTED`.
- Remaining warnings: simple PD trot is not Unitree production WBC, some zero-impulse full-order trials fail, `h_imp` remains uncalibrated, and final statistical inference should be regenerated for final validated data.

## 2026-04-28T01:45:40+09:00 Stage B Gazebo full dry-run via Docker

- Host ROS Noetic was unavailable.
- Docker image `conditional-lateralization-noetic:local` was used for full-config ROS Noetic dry-run.
- Controllers launched in dry-run: symmetric, always_asymmetric, conditional.
- Launch was dry-run only and did not start hardware communication.
