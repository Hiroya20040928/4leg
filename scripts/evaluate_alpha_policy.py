#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from envs.lateralization_alpha_env import LateralizationAlphaEnv  # noqa: E402


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def sigmoid(x: float) -> float:
    return 1.0 / (1.0 + math.exp(-max(-60.0, min(60.0, x))))


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate the optional alpha-gate scaffold policy.")
    parser.add_argument("--policy", required=True)
    parser.add_argument("--episodes", type=int, default=1000)
    parser.add_argument("--output-dir", default="outputs/rl_alpha/eval_001")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    model = json.loads(Path(args.policy).read_text(encoding="utf-8"))
    weights = np.asarray(model["weights"], dtype=float)
    bias = float(model["bias"])
    env = LateralizationAlphaEnv(seed=args.seed)
    obs, _ = env.reset(seed=args.seed)
    rows = []
    total_reward = 0.0
    recovered = 0
    nominal_alpha = []
    for episode in range(args.episodes):
        alpha = sigmoid(float(np.dot(obs, weights) + bias))
        obs, reward, _terminated, _truncated, info = env.step([alpha])
        total_reward += reward
        recovered += int(bool(info["recovered_proxy"]))
        if bool(info["nominal"]):
            nominal_alpha.append(float(info["alpha"]))
        rows.append({"episode": episode, "reward": reward, **info})

    with (out_dir / "eval_trials.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=sorted({k for row in rows for k in row}))
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        "episodes": args.episodes,
        "mean_reward": total_reward / max(1, args.episodes),
        "recovery_proxy_rate": recovered / max(1, args.episodes),
        "mean_nominal_alpha": float(np.mean(nominal_alpha)) if nominal_alpha else 0.0,
        "git_commit": git_commit(),
        "note": "Reduced-order alpha scaffold evaluation only; not full-order or hardware evidence.",
    }
    (out_dir / "eval_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[alpha-eval] recovery_proxy_rate={summary['recovery_proxy_rate']:.3f}; wrote {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
