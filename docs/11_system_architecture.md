# 11 System Architecture

Main packages:

- `python/a1_boundary`: reduced state, impulse jump, surrogate, margin, gate, sensitivity.
- `python/a1_experiments`: trial config, recovery classifier, logging.
- `python/a1_analysis`: result loading, plots, summaries, reports.
- `sim_pybullet`: Stage A runner, controllers, disturbance interface, fallback simulation.
- `ros_ws/src/a1_lateral_recovery`: Stage B ROS/Gazebo dry-run package.

Data flow:

```text
config -> trial runner -> simulator/controller -> logger -> analysis -> report
```

The controller stack:

```text
PhaseEstimator
PushImpulseEstimator
BoundarySurrogate
CaptureMarginGate
LateralizationPolicy
HybridStanceSwingMapper
SafetyMonitor
ExperimentLogger
RecoveryClassifier
```

