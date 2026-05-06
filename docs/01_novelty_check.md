# 01 Novelty Check

Existing research already contains the individual elements relevant to this project:

- Capturability for legged and quadruped systems exists.
- Lateral push recovery exists.
- Foothold correction exists.
- Contact timing adjustment exists.
- GRF optimization exists.
- Left-right asymmetric gait/control for roll suppression exists.

The novelty is not any one of those individual components. The intended novelty is the way they are connected:

`phase-dependent boundary -> risk margin -> conditional asymmetry`

More specifically, this project studies a symmetric trot where a projected captureability boundary is estimated in a phase- and roll-aware state, and lateralized left-right compensation is activated sparsely only near the boundary.

## Close Prior Work

- Chen 2023 is the most important prior for quadruped capturability and timing-dependent push recovery.
- Barasuol 2013 is close prior work for lateral push and foothold reaction.
- Sun 2021 is close prior work for simultaneous step timing and step location adjustment.
- Boussema 2019 is close prior work for feasible impulse set based disturbance recovery.
- Bledt/Kim 2019 is close prior work for real-time footstep and GRF optimization.
- Kitani 2019 is direct conceptual prior for suppressing roll through left-right asymmetry.
- PA-LOCO and other learning-based robust locomotion approaches are strong baseline lineages. The distinction here is interpretability through the boundary margin and the sparse mechanism.

## Claims To Avoid

- Do not claim first quadruped capturability.
- Do not claim first push recovery.
- Do not claim first simultaneous footstep and GRF optimization.
- Do not claim that quick simulation results prove hardware effectiveness.
- Do not claim the projected boundary is the full-state captureability boundary.

