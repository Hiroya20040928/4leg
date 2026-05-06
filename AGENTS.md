# Agent Operating Notes

The fixed research claim is **phase- and roll-aware boundary-conditioned lateralization in symmetric trot**.

Do not broaden the novelty claim. Avoid claiming first quadruped capturability, first push recovery, or first footstep/GRF simultaneous optimization.

Implementation rules:

- Keep hardware disconnected. Do not send Unitree UDP, LCM, SDK, ROS-to-real, or low-level commands.
- Treat all hardware work as readiness-only, dry-run-only, `not-hardware-tested`.
- Preserve quick/full distinctions in generated outputs.
- Record failed, unverified, or environment-dependent parts in `BLOCKERS.md`.
- Record implementation assumptions and simplifications in `ASSUMPTIONS.md`.
- Safety violations must produce `trial_status = failed_safety` and must never be counted as recovered.
- A1 high-level walking in Gazebo must not be assumed. Use simplified PD trot simulation when needed and label it.

Controller comparison must include:

- `SymmetricTrotController`
- `AlwaysAsymmetricController`
- `ConditionalLateralizationController`

Hybrid trot caution:

Trot stance alternates by diagonal pair. Left-right lateralization must not collapse into a naive diagonal-pair command. Current stance legs receive GRF bias; upcoming ipsilateral swing legs receive touchdown advance and lateral foothold offset.

