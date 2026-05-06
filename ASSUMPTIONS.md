# Assumptions

Last updated: 2026-04-29

## Environment Assumptions

- The requested target environment is Ubuntu 20.04 / Python 3.8 / ROS Noetic. The detected workspace is Ubuntu 22.04 / Python 3.10. This repository remains compatible where practical, but ROS Noetic installation is not assumed on Ubuntu 22.04.
- Ubuntu 20.04 / ROS Noetic execution is provided through Docker image `conditional-lateralization-noetic:local` because host sudo is not available and host Noetic packages are not installed.
- GUI variables are present (`DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`). Simulation scripts try GUI mode when requested, but if PyBullet/Gazebo cannot create a visible GUI, they fall back only with an explicit note in logs and blockers.

## Modeling Assumptions

- The online boundary is a projection of full-state captureability into `z = [sigma, vy, phi, phi_dot]`; it is not the full capture set.
- Quick Stage A attempts to load the vendored Unitree A1 plugin-stripped URDF in PyBullet. The current quick run succeeded with `simulator=pybullet_a1_urdf`, but trial outcomes still come from the quick proxy recovery model, not validated full-order A1 locomotion.
- Stage A full has been run as a full proxy matrix. It is useful for pipeline stress-testing and report generation, but it is not a substitute for validated full-order A1 walking dynamics.
- Stage A full-order validation has also been run with the A1 URDF, PyBullet contact dynamics, IK foot targets, 12-joint PD control, lateral impulse injection, and physical simulator injection of foothold/touchdown/GRF-link-force channels.
- If A1 URDF or PyBullet is unavailable, Stage A falls back to a clearly labeled simplified quadruped path. Such fallback runs are pipeline verification only.
- The vendored A1 URDF is also used for Gazebo model-spawn verification. Gazebo plugin tags are stripped from a generated URDF so missing optional Unitree plugins and hardware-adjacent controller launches do not block spawn-only validation.
- PyBullet reported missing inertial data for some helper links in the imported Unitree URDF. This is treated as a model-fidelity limitation, not as a confirmed physical parameter source.
- Physical parameters that are not verified from URDF are not treated as known constants. Config files separate `value`, `source`, and `confidence`.
- The reduced lateral-roll model is an initialization and analysis aid, not a proof of full-order recoverability.

## Control Assumptions

- `Delta p_y`, `Delta t_td`, `Delta lambda_z`, and lateral-force channels are represented in the policy interface. In full-order validation, `Delta p_y` changes IK foot targets, `Delta t_td` shifts the leg phase/touchdown schedule, and `Delta lambda_z`/lateral force are injected as simulation-only link forces on stance/contact legs.
- The full-order GRF channel is a simulator link-force realization, not a hardware WBC torque allocation. Quick/fallback simulation still reports GRF as a proxy.
- Stage B nodes are dry-run simulation scaffolds. The A1 Gazebo quick launch verifies model spawn and ROS topic scaffolding only; it does not assume Unitree high-level walking control exists.
- The full-order validation controller is a simple research PD trot, not Unitree production walking control. Its gains must not be used on hardware without separate review and tuning.

## Research Claim Boundary

- Novelty is the integration of phase-dependent boundary, risk margin, and conditional sparse asymmetry in symmetric trot.
- Existing work already covers capturability, lateral push recovery, foothold reaction, timing adjustment, feasible impulse sets, footstep/GRF optimization, and left-right roll suppression as separate or related ideas.
