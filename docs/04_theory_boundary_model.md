# 04 Theory Boundary Model

The full captureability of a quadruped depends on full robot state, contacts, actuator limits, terrain, controller state, and disturbances. This project does not identify the full-state capture boundary.

Instead, it estimates a **projected captureability boundary** in the online state:

```text
z = [sigma, vy, phi, phi_dot]
```

from the reduced state:

```text
x = [y, y_dot, phi, phi_dot, sigma]^T
```

This projected boundary is used for online risk gating, not as a proof of full-order viability.

## Lateral Impulse Model

A lateral impulse `Jy` is applied to the trunk. A first-order jump approximation is:

```text
vy_plus = vy_minus + Jy / m
phi_dot_plus = phi_dot_minus + h_imp * Jy / I_x
```

where:

- `m`: robot mass or effective trunk/body mass
- `h_imp`: moment arm between impulse line and roll axis
- `I_x`: roll inertia

If these values cannot be verified from URDF, they remain uncertain. Configuration files store `value`, `source`, and `confidence` separately.

## Boundary Identification

The boundary is built in three layers:

1. Analytical approximation: lateral LIP plus roll proxy. This is only an initial guess.
2. Numerical search: phase-dependent `Jmax(z)` is estimated for each phase/state.
3. Full-order simulation labeling: PyBullet or Gazebo trials are labeled recover/fail, then a surrogate estimates `P_recover`.

Probability thresholds:

- `J50`: impulse where `P_recover = 0.5`
- `J95`: impulse where `P_recover = 0.95`

The quick path uses logistic regression. The full path may add monotonic splines or Gaussian process surrogates.

Quick logistic model:

```text
logit(P_recover) =
  beta0
  + beta1 * Jy
  + beta2 * vy
  + beta3 * phi
  + beta4 * phi_dot
  + beta5 * sin(sigma)
  + beta6 * cos(sigma)
  + beta7 * Jy * sin(sigma)
  + beta8 * Jy * cos(sigma)
```

Optional full-model extensions may add controller, speed, friction, and noise terms. Such extensions must not change the novelty claim.
