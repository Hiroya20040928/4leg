# 00 Research Summary

This project evaluates a sparse lateral recovery controller for symmetric trot under lateral impulses.

Fixed novelty statement:

> Phase- and roll-aware boundary-conditioned lateralization in symmetric trot.

The controller identifies a phase-dependent and roll-aware projected captureability boundary for lateral disturbance recovery. When the robust margin to that boundary becomes small, it temporarily lateralizes left/right leg-group commands:

- lateral foothold offset
- touchdown timing adjustment
- vertical load / GRF-bias proxy
- lateral force proxy when available

The method is compared against:

- `SymmetricTrotController`: nominal symmetric trot with no lateral asymmetric compensation.
- `AlwaysAsymmetricController`: same lateralization law with `alpha = 1` at all times.
- `ConditionalLateralizationController`: margin-gated lateralization.

All executable experiments in this repository are simulation-only. Stage C is readiness documentation only and is `not-hardware-tested`.

