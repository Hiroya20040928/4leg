# 07 Stage A PyBullet Protocol

Stage A applies a lateral trunk impulse over a short pulse. The force command is:

```text
force = Jy / duration
```

Required logging fields are implemented in the trial logger:

- trial identifiers and timestamp
- git hash when available
- simulator label
- controller type
- seed, speed, friction, phase, impulse
- impulse force and duration
- pre/post lateral velocity and roll-rate proxies
- peak roll, settling time, body height, lateral deviation, yaw drift
- energy proxy and GRF bias proxy
- contact sequence
- capture margin and robust margin summaries
- safety status, trial status, failure reason

The runner first attempts to load the vendored Unitree A1 plugin-stripped URDF and logs `simulator=pybullet_a1_urdf` when successful. If A1 URDF is unavailable or cannot be loaded, the runner uses a simplified quadruped and labels the simulator accordingly. In both cases, quick outcomes are pipeline verification unless full-order contact/controller fidelity is separately validated.
