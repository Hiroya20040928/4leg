# Hardware Transition Notes

## Current Status

The current implementation is simulation-only. The repository status remains `not-hardware-tested` until real Unitree A1 logs, safety records, and repeatable hardware trials are added.

PyBullet `applyExternalForce` is not a hardware command. It does not equal WBC, QP contact-force control, Unitree SDK torque control, or any verified real-robot GRF interface.

## What Must Change Before Hardware

A real A1 experiment needs one of the following hardware-safe control paths:

- Send only bounded foot target corrections to the existing locomotion stack.
- Test only foot placement and touchdown timing at first.
- Convert `lambda_z` and `f_y` into a WBC or QP contact-force objective.
- Convert contact force targets into joint torque by `tau = J(q)^T F`, with torque limits and contact-state validation.

The current `lambda_z_bias` and `f_y_bias` channels must stay disabled for first hardware tests unless a verified force-control stack exists.

## First Hardware Stage

The first hardware stage should use:

- very low speed,
- small `max_lateral_foot_offset`,
- small timing shift,
- `enable_load_bias_channel: false`,
- `enable_lateral_force_channel: false`,
- no sudden manual push,
- tether or support frame,
- soft mat,
- physical emergency stop,
- operator-controlled stop condition,
- full logging of command, state, contact estimate, IMU, joint state, and safety monitor.

Initial trials should use small disturbance-equivalent inputs in software, not a human side push. Only after nominal gait, bounded foot placement, and emergency stop are verified should real lateral disturbance tests be considered.

## Safety Constraints

The hardware implementation must enforce:

- maximum foot offset,
- maximum phase shift,
- maximum roll,
- maximum pitch,
- maximum yaw drift,
- maximum lateral drift,
- joint position and velocity limits,
- torque or current limits,
- contact loss detection,
- low-speed mode,
- immediate zero-command / damping mode,
- emergency stop.

The controller must not rely on `recovered` labels from simulation. Hardware safety decisions must use live state limits.

## Documentation Rules

Do not write:

- "validated on A1 hardware",
- "safe to transfer directly to real hardware",
- "GRF control implemented on hardware",
- "WBC verified",
- "RL-trained controller",

unless the corresponding hardware logs, controller implementation, model files, run commands, and evaluation results are present.

Acceptable wording in the current state:

- "full-order A1 URDF PyBullet simulation",
- "simulation-only link force",
- "pre-hardware design",
- "not hardware tested",
- "candidate controller for later WBC/QP conversion".

## Required Exit Criteria Before Real Push Tests

Before any physical lateral push, the following must be complete:

- 1 km or equivalent long-duration nominal hardware walking without lateralization,
- repeated nominal walking with foot placement channel enabled at small amplitude,
- repeated nominal walking with touchdown timing channel enabled at small amplitude,
- emergency stop test,
- bounded command test under sensor dropouts,
- rollback configuration for symmetric trot,
- human-readable run sheet and stop criteria,
- review by a human supervisor familiar with quadruped safety.
