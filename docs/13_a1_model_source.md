# A1 URDF/Gazebo Model Source

Status: `simulation`, `not-hardware-tested`

The A1 description used by this repository was fetched from Unitree's public
`unitree_ros` repository and vendored as `ros_ws/src/a1_description`.

- Upstream repository: `https://github.com/unitreerobotics/unitree_ros.git`
- Upstream commit: `202c59879872d0c8d61ab20b93eaedd9ec04b144`
- Upstream commit date: `2026-04-24T17:07:40+08:00`
- Copied subtree: `robots/a1_description`

Hardware-facing packages, SDK bridges, ROS-to-real nodes, and Unitree controller
launch files were not imported into this workspace. The Stage B A1 Gazebo quick
path only starts Gazebo, spawns the A1 model, and runs this repository's dry-run
monitor/controller scaffolding.

## Plugin Handling

The upstream A1 URDF includes Gazebo plugin references such as
`libgazebo_ros_control.so`, `libgazebo_ros_force.so`, Unitree foot-contact
plugins, and visualization plugins. Those plugins are useful for a fuller
Unitree Gazebo stack, but they pull in additional dependencies and controller
launch behavior that is outside this dry-run safety boundary.

For the quick dry-run, `scripts/make_a1_sim_urdf.py` generates:

`ros_ws/src/a1_description/urdf/a1_sim_no_plugins.urdf`

This generated URDF keeps A1 links, joints, inertials, meshes, transmissions,
and non-plugin Gazebo material/friction tags, while removing all `<plugin>`
elements. The generated model is suitable for verifying that the A1 model can be
spawned in Gazebo without hardware communication. It is not a validated
full-order A1 walking experiment.

The same plugin-stripped URDF is also attempted in Stage A PyBullet quick. The
current dry-run loaded it successfully and logged `simulator=pybullet_a1_urdf`.
PyBullet reported missing inertial data for several helper links in the upstream
model import; those warnings are treated as model-fidelity limitations, and the
quick trial outcomes remain proxy pipeline verification rather than validated
A1 full-order dynamics.

## Verified Parameters From URDF

- Total inertial mass sum in `urdf/a1.urdf`: `13.741 kg`
- Trunk mass: `6.0 kg`
- Trunk roll inertia `ixx`: `0.0158533 kg m^2`

These values are recorded as URDF-derived model parameters, not as measured
hardware values. The impulse moment arm remains experiment-device dependent and
is not fixed by the URDF.
