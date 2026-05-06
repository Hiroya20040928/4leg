# 12 Result Interpretation Guide

Quick results are pipeline verification only:

- use them to check logging, plotting, controller switching, and safety flags
- do not use them as a research conclusion
- do not report quick `J50` or `J95` as final values

Full simulation may support claims if:

- A1 model and contact dynamics are verified
- enough seeds are run
- controller comparisons include symmetric and always-asymmetric baselines
- confidence intervals are reported
- failure modes are classified

Expected pattern if the proposal works:

- conditional lateralization improves maximum recoverable impulse over symmetric trot
- the improvement is largest near worst phases
- conditional lateralization has lower weak-push yaw drift, lateral deviation, or energy proxy than always-asymmetric control
- hard-push recovery approaches always-asymmetric behavior near the boundary

