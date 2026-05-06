# 05 Control Design

The online controller computes:

```text
u = u_sym + alpha(m_rob) * Delta u_lat
```

where `alpha` is produced by a hysteretic capture-margin gate.

## Capture Margin

```text
m_cap = Jmax(z) - abs(Jy_hat)
m_rob = m_cap - eps_model(sigma)
```

Quick experiments may use a conservative default `eps_model`. Full experiments estimate phase-dependent residuals and use the 95th percentile plus delay/noise buffer.

Gate:

- `m_rob >= delta_off`: `alpha = 0`
- `delta_on < m_rob < delta_off`: smooth transition
- `m_rob <= delta_on`: `alpha = 1`

`delta_off` is 20% to 40% larger than `delta_on` to prevent chatter.

## Lateralization Vector

```text
Delta u_lat = [
  Delta p_y,L,
  Delta p_y,R,
  Delta t_td,L,
  Delta t_td,R,
  Delta lambda_z,L,
  Delta lambda_z,R,
  Delta f_y,L,
  Delta f_y,R
]^T
```

For lateral push sign `s = sign(Jy_hat)`, with `s_L = +1` and `s_R = -1`:

```text
Delta p_y,i = s * s_i * sat(kJ * abs(Jy_hat) + kv * abs(vy) + kphi * abs(phi) + kw * abs(phi_dot))
Delta t_td,i = -s * s_i * sat(cv * abs(vy) + cw * abs(phi_dot))
Delta lambda_z,i = s * s_i * sat(lphi * abs(phi) + lw * abs(phi_dot))
Delta lambda_z,L + Delta lambda_z,R = 0
```

Safety constraints include friction cone, joint limits, self collision, swing clearance, roll envelope, yaw drift, body height, and NaN command checks.

## Hybrid Trot Mapping

Trot alternates diagonal support pairs. Therefore, the implementation must not apply the same command to both left legs or both right legs blindly.

- Current stance legs receive GRF/load-bias commands.
- Upcoming ipsilateral swing legs receive touchdown advance and lateral foothold offset.
- Current contact mode, next swing leg, and phase are explicit.

