# Structured RL Alpha Gate

The RL path is optional and deliberately narrow. It must not replace the explainable lateralization equations, and it must not directly output the 12 joint commands.

## Allowed First Step

The first learning target is only:

```text
alpha in [0, 1]
```

The four physical channels remain:

- foot lateral offset,
- touchdown advance,
- vertical load bias,
- lateral force bias.

Learning changes only the gate amount. This preserves the structure needed for ablation and thesis explanation.

## Observation

```text
obs = [
    sigma,
    sin(2*pi*sigma),
    cos(2*pi*sigma),
    jy_hat,
    vy,
    phi,
    phi_dot,
    m_cap,
    m_rob,
    speed,
    friction
]
```

## Current Implementation Status

`envs/lateralization_alpha_env.py` is a one-step reduced-order scaffold for testing the alpha-policy training and evaluation pipeline. It is not full-order PyBullet, not PPO/SAC, and not hardware evidence.

`scripts/train_alpha_policy.py` currently trains a small linear sigmoid alpha gate by dependency-free random search. This keeps the pipeline reproducible on machines without stable-baselines3. It creates `best_model.json`, not a hardware-ready controller.

Before writing "learned alpha conditional" as a research result, the following are required:

- saved policy,
- training command,
- training history,
- evaluation command,
- reduced-order evaluation results,
- full-order PyBullet re-evaluation results,
- comparison against `conditional_all_channels` and `optimized_conditional`,
- documentation of failure and mismatch cases.

## Forbidden Claims

Do not claim:

- the robot gait is trained by RL,
- the controller is hardware-safe,
- the learned policy is superior,
- direct joint-control RL was used,
- full-order transfer is guaranteed.

The current scaffold exists so that alpha-gate learning can be added later without breaking the baseline hand-designed controller.
