# 09 Stage C Hardware Readiness Only

This document is a readiness checklist only. It is `hardware-ready` planning and `not-hardware-tested`.

## Mandatory Pre-Connection Checks

- Confirm this repository has not launched hardware communication nodes.
- Confirm A1 SDK version in a separate memo before any future hardware work.
- Confirm A1 and PC network separation.
- Confirm dry-run-only mode before any launch.
- Confirm `HARDWARE_ENABLE` is unset or `0`.
- Confirm emergency stop functionality with humans clear of the robot.
- Confirm overhead belay or gantry setup.
- Confirm personnel roles: operator, safety observer, push-device operator, data logger.
- Confirm robot safety perimeter.
- Confirm battery voltage and motor temperature.
- Confirm floor friction condition and documentation.
- Confirm pendulum or linear pusher calibration.
- Confirm impulse calibration method.
- Confirm push trigger phase error target.
- Confirm trial stop criteria.
- Confirm fall protection.
- Confirm logging checklist.
- Confirm synchronized video recording checklist.
- First future hardware trial must start from minimum impulse.

## Representative Hardware Design

Future hardware experiments should use representative phases from Stage A/B:

- one best phase
- one worst phase
- two speeds
- two floors
- three controllers
- adaptive staircase or Bayesian logistic design
- about 15 pushes per representative controller condition
- about 360 pushes maximum

Full factorial hardware testing is intentionally avoided because damage risk, temperature, battery, and safety constraints dominate.

## Simulation-Hardware Gap Log

Before hardware, humans must record:

- robot mass and inertia source
- contact/friction differences
- actuator limits
- communication latency
- sensor delay and noise
- push calibration uncertainty
- controller channel differences from simulation

