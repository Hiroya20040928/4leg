#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import random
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


def policy(obs: np.ndarray, weights: np.ndarray, bias: float) -> float:
    return sigmoid(float(np.dot(obs, weights) + bias))


def evaluate(weights: np.ndarray, bias: float, episodes: int, seed: int) -> float:
    env = LateralizationAlphaEnv(seed=seed)
    total = 0.0
    obs, _ = env.reset(seed=seed)
    for i in range(episodes):
        alpha = policy(obs, weights, bias)
        obs, reward, _terminated, _truncated, _info = env.step([alpha])
        total += reward
    return total / max(1, episodes)


def main() -> int:
    parser = argparse.ArgumentParser(description="Train a tiny structured alpha-gate policy scaffold.")
    parser.add_argument("--timesteps", type=int, default=200000)
    parser.add_argument("--output-dir", default="outputs/rl_alpha/run_001")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--population", type=int, default=24)
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    obs_dim = 11
    episodes_per_eval = max(20, min(250, args.timesteps // max(1, args.population)))
    generations = max(1, args.timesteps // max(1, episodes_per_eval * args.population))
    best_weights = np.zeros(obs_dim, dtype=float)
    best_bias = -2.0
    best_score = evaluate(best_weights, best_bias, episodes_per_eval, args.seed)
    rows = []

    for gen in range(generations):
        sigma = max(0.05, 0.8 * (0.97**gen))
        for member in range(args.population):
            candidate_w = best_weights + np.asarray([rng.gauss(0.0, sigma) for _ in range(obs_dim)], dtype=float)
            candidate_b = best_bias + rng.gauss(0.0, sigma)
            score = evaluate(candidate_w, candidate_b, episodes_per_eval, args.seed + gen * 1009 + member)
            rows.append({"generation": gen, "member": member, "score": score, "best_score_before": best_score})
            if score > best_score:
                best_score = score
                best_weights = candidate_w
                best_bias = candidate_b

    model = {
        "model_type": "linear_sigmoid_alpha_gate_scaffold",
        "weights": [float(x) for x in best_weights],
        "bias": float(best_bias),
        "score_proxy": float(best_score),
        "obs": ["sigma", "sin_sigma", "cos_sigma", "jy_hat", "vy", "phi", "phi_dot", "m_cap", "m_rob", "speed", "friction"],
        "git_commit": git_commit(),
        "note": "Reduced-order alpha-gate scaffold only; not full-order or hardware evidence.",
    }
    (out_dir / "best_model.json").write_text(json.dumps(model, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    with (out_dir / "training_history.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["generation", "member", "score", "best_score_before"])
        writer.writeheader()
        writer.writerows(rows)
    (out_dir / "training_report.md").write_text(
        "# Alpha Policy Training Scaffold\n\n"
        "This trains only a tiny linear sigmoid alpha gate in a reduced-order scaffold. "
        "It is not a PPO/SAC robot policy and must not be used as hardware evidence.\n\n"
        f"- best proxy score: `{best_score:.6f}`\n"
        f"- git_commit: `{git_commit()}`\n",
        encoding="utf-8",
    )
    print(f"[alpha-train] wrote scaffold model to {out_dir / 'best_model.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
