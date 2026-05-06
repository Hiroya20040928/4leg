# A1 Description Upstream Source

Status: `simulation`, `not-hardware-tested`

The files in this package were vendored from:

- Repository: `https://github.com/unitreerobotics/unitree_ros.git`
- Upstream commit used: `202c59879872d0c8d61ab20b93eaedd9ec04b144`
- Upstream commit date: `2026-04-24T17:07:40+08:00`
- Local source path used during import: `/home/hiroya0928/unitree_a1_lab/third_party/unitree_ros/robots/a1_description`

Only `robots/a1_description` was copied into this repository. Hardware-facing
packages and controller launch files from `unitree_ros` were not copied and are
not used by this project.

The generated file `urdf/a1_sim_no_plugins.urdf` is produced from upstream
`urdf/a1.urdf` by `scripts/make_a1_sim_urdf.py`. It removes Gazebo `<plugin>`
tags so that dry-run Gazebo spawn does not depend on optional Unitree plugins or
controller/hardware-adjacent packages. This does not make the result a validated
full-order A1 locomotion experiment.
