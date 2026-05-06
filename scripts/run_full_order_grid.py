#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from typing import Callable, Iterable, Mapping

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from full_order_a1 import A1FullOrderPyBullet, FullOrderTrial, default_configs, load_yaml, write_rows  # noqa: E402


CONFIG_DIR = ROOT / "ros_ws/src/a1_lateral_recovery/config"


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def parse_floats(text: str) -> list[float]:
    return [float(x) for x in text.split(",") if x.strip()]


def parse_ints(text: str) -> list[int]:
    return [int(x) for x in text.split(",") if x.strip()]


def phase_values(args: argparse.Namespace) -> list[float]:
    if args.phase_values:
        return [v % 1.0 for v in parse_floats(args.phase_values)]
    return [i / float(args.phase_bins) for i in range(args.phase_bins)]


def load_param_bundle(path_text: str | None) -> tuple[dict, dict]:
    controller_params, boundary_params = default_configs()
    if not path_text:
        return controller_params, boundary_params
    data = load_yaml(Path(path_text))
    if "controller_params" in data or "boundary_params" in data:
        controller_params.update(data.get("controller_params", {}) or {})
        boundary_params.update(data.get("boundary_params", {}) or {})
    else:
        controller_params.update(data)
    return controller_params, boundary_params


def write_csv(path: Path, rows: Iterable[Mapping[str, object]]) -> None:
    rows = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = sorted({k for row in rows for k in row.keys()})
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows: list[dict]) -> list[dict]:
    grouped: dict[str, list[dict]] = defaultdict(list)
    for row in rows:
        grouped[str(row["controller_type"])].append(row)
    summary = []
    for controller, items in sorted(grouped.items()):
        n = len(items)
        recovered = sum(1 for r in items if r["trial_status"] == "recovered")
        mean = lambda key: float(np.mean([float(r[key]) for r in items])) if items else 0.0
        summary.append(
            {
                "controller_type": controller,
                "trials": n,
                "recovered": recovered,
                "recovery_rate": recovered / n if n else 0.0,
                "mean_roll_peak": mean("roll_peak"),
                "mean_pitch_peak": mean("pitch_peak"),
                "mean_lateral_deviation_max": mean("lateral_deviation_max"),
                "mean_yaw_drift_max": mean("yaw_drift_max"),
                "mean_energy_proxy": mean("energy_proxy"),
                "mean_alpha_integral": mean("alpha_integral"),
                "mean_cost_score": mean("cost_score"),
            }
        )
    return summary


def plot_controller_summary(summary: list[dict], out_dir: Path) -> None:
    if not summary:
        return
    controllers = [str(r["controller_type"]) for r in summary]
    for key, ylabel, filename in [
        ("recovery_rate", "recovery_rate", "full_order_recovery_rate_bar.png"),
        ("mean_roll_peak", "roll_peak [rad]", "full_order_roll_peak_bar.png"),
        ("mean_lateral_deviation_max", "lateral_deviation_max [m]", "full_order_lateral_deviation_bar.png"),
        ("mean_energy_proxy", "energy_proxy", "full_order_energy_bar.png"),
        ("mean_alpha_integral", "alpha_integral [s]", "full_order_alpha_integral_bar.png"),
    ]:
        fig, ax = plt.subplots(figsize=(9, 4.5))
        ax.bar(controllers, [float(r[key]) for r in summary])
        ax.set_ylabel(ylabel)
        ax.set_xticks(range(len(controllers)), controllers, rotation=25, ha="right")
        ax.set_title(f"Full-order PyBullet {ylabel}")
        fig.tight_layout()
        fig.savefig(out_dir / filename, dpi=180)
        plt.close(fig)


def make_video_callback(
    env: A1FullOrderPyBullet,
    path: Path,
    fps: float,
    width: int,
    height: int,
    record_every_n: int,
) -> tuple[Callable[[A1FullOrderPyBullet, int, float, Mapping[str, object]], None] | None, Callable[[], None]]:
    try:
        import cv2
    except Exception:
        print("[full-order-grid] cv2 is unavailable; --record-video was ignored.")
        return None, lambda: None

    path.parent.mkdir(parents=True, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(path), fourcc, float(fps), (int(width), int(height)))
    if not writer.isOpened():
        print(f"[full-order-grid] could not open video writer: {path}")
        return None, lambda: None

    frame_interval = max(1, int(record_every_n))

    def capture_frame(sim: A1FullOrderPyBullet, step: int, t: float, state: Mapping[str, object]) -> None:
        if step % frame_interval != 0:
            return
        p = sim.p
        pos = state["pos"]
        target = [float(pos[0]) + 0.20, float(pos[1]), 0.24]
        view = p.computeViewMatrixFromYawPitchRoll(
            cameraTargetPosition=target,
            distance=1.75,
            yaw=38.0,
            pitch=-24.0,
            roll=0.0,
            upAxisIndex=2,
            physicsClientId=sim.client,
        )
        proj = p.computeProjectionMatrixFOV(
            fov=55.0,
            aspect=float(width) / float(height),
            nearVal=0.02,
            farVal=20.0,
            physicsClientId=sim.client,
        )
        renderer = p.ER_BULLET_HARDWARE_OPENGL if sim.gui_used else p.ER_TINY_RENDERER
        _, _, rgba, _, _ = p.getCameraImage(
            int(width),
            int(height),
            viewMatrix=view,
            projectionMatrix=proj,
            renderer=renderer,
            physicsClientId=sim.client,
        )
        image = np.asarray(rgba, dtype=np.uint8).reshape((int(height), int(width), 4))
        bgr = cv2.cvtColor(image[:, :, :3], cv2.COLOR_RGB2BGR)
        cv2.putText(bgr, f"t={t:.2f}s", (24, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (245, 245, 245), 2, cv2.LINE_AA)
        writer.write(bgr)

    return capture_frame, writer.release


def build_trials(args: argparse.Namespace) -> list[FullOrderTrial]:
    trials: list[FullOrderTrial] = []
    idx = 0
    for controller in args.controllers:
        for phase in phase_values(args):
            for impulse in parse_floats(args.impulse_values):
                for seed in parse_ints(args.seeds):
                    trials.append(
                        FullOrderTrial(
                            trial_id=f"full_order_grid_{idx:06d}",
                            controller_type=controller,
                            seed=seed,
                            phase_target=phase,
                            impulse_target=impulse,
                            speed=float(args.speed),
                            friction=float(args.friction),
                            duration=float(args.duration),
                            push_time=float(args.push_time),
                        )
                    )
                    idx += 1
    return trials


def representative_report(rows: list[dict], out_dir: Path, args: argparse.Namespace) -> None:
    by_case: dict[tuple[float, float, int], dict[str, dict]] = defaultdict(dict)
    for row in rows:
        key = (float(row["phase_target"]), float(row["impulse_target"]), int(row["seed"]))
        by_case[key][str(row["controller_type"])] = row

    def replay(row: dict) -> str:
        return (
            "python scripts/run_full_order_grid.py "
            f"--controllers {row['controller_type']} "
            f"--phase-values {float(row['phase_target']):.6f} "
            f"--impulse-values {float(row['impulse_target']):.6f} "
            f"--seeds {int(row['seed'])} "
            f"--speed {float(row['speed']):.6f} --friction {float(row['friction']):.6f} "
            "--gui --output-dir outputs/full_order_grid/replay_case"
        )

    cases: list[tuple[str, dict]] = []
    for _, items in by_case.items():
        sym = items.get("symmetric")
        cond = items.get("conditional_all_channels") or items.get("conditional")
        opt = items.get("optimized_conditional")
        always = items.get("always_asymmetric")
        if sym and cond and sym["trial_status"] != "recovered" and cond["trial_status"] == "recovered":
            cases.append(("symmetric failed, conditional recovered", cond))
        if cond and opt and cond["trial_status"] != "recovered" and opt["trial_status"] == "recovered":
            cases.append(("conditional failed, optimized recovered", opt))
        if always and always["trial_status"] == "recovered" and (float(always["yaw_drift_max"]) > 0.25 or float(always["energy_proxy"]) > 5.0):
            cases.append(("always_asymmetric recovered but high yaw/energy", always))
        if items and all(r["trial_status"] != "recovered" for r in items.values()):
            cases.append(("all controllers failed", next(iter(items.values()))))
        if items and all(r["trial_status"] == "recovered" for r in items.values()):
            cases.append(("all controllers recovered", next(iter(items.values()))))

    seen = set()
    lines = [
        "# Representative full-order cases",
        "",
        "These commands replay single PyBullet cases. Results are simulation-only and do not imply hardware validation.",
        "",
    ]
    for label, row in cases:
        key = (label, row["controller_type"], row["phase_target"], row["impulse_target"], row["seed"])
        if key in seen:
            continue
        seen.add(key)
        lines.extend(
            [
                f"## {label}",
                "",
                f"- controller: `{row['controller_type']}`",
                f"- phase: `{float(row['phase_target']):.3f}`",
                f"- impulse: `{float(row['impulse_target']):.3f}` Ns",
                f"- seed: `{int(row['seed'])}`",
                f"- status: `{row['trial_status']}`",
                "",
                "```bash",
                replay(row),
                "```",
                "",
            ]
        )
        if len(seen) >= 8:
            break
    (out_dir / "representative_cases.md").write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Run full-order A1 PyBullet phase/impulse grid.")
    parser.add_argument("--controllers", nargs="+", default=["symmetric", "conditional_all_channels", "always_asymmetric"])
    parser.add_argument("--phase-bins", type=int, default=16)
    parser.add_argument("--phase-values", default="")
    parser.add_argument("--impulse-values", default="0,1,2,3,4,5,6,7,8")
    parser.add_argument("--seeds", default="0,1,2")
    parser.add_argument("--speed", type=float, default=0.35)
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--duration", type=float, default=3.2)
    parser.add_argument("--push-time", type=float, default=1.0)
    parser.add_argument("--controller-params", default="")
    parser.add_argument("--output-dir", default="outputs/full_order_grid/run_001")
    parser.add_argument("--gui", dest="gui", action="store_true")
    parser.add_argument("--no-gui", dest="gui", action="store_false")
    parser.set_defaults(gui=False)
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--record-every-n", type=int, default=8)
    parser.add_argument("--video-width", type=int, default=1280)
    parser.add_argument("--video-height", type=int, default=720)
    parser.add_argument("--video-fps", type=float, default=30.0)
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if args.gui and not os.environ.get("DISPLAY"):
        print("[full-order-grid] --gui was requested but DISPLAY is unset; PyBullet will fall back to DIRECT/headless.")

    controller_params, boundary_params = load_param_bundle(args.controller_params or None)
    trials = build_trials(args)
    rows: list[dict] = []
    sim = A1FullOrderPyBullet(gui=bool(args.gui))
    try:
        for i, trial in enumerate(trials):
            callback = None
            close_video = lambda: None
            if args.record_video:
                video_path = out_dir / "videos" / f"{trial.trial_id}_{trial.controller_type}.mp4"
                callback, close_video = make_video_callback(
                    sim,
                    video_path,
                    args.video_fps,
                    args.video_width,
                    args.video_height,
                    args.record_every_n,
                )
            try:
                row = sim.run_trial(trial, controller_params, boundary_params, frame_callback=callback, realtime=bool(args.gui))
            finally:
                close_video()
            row["git_commit"] = git_commit()
            row["command"] = " ".join(sys.argv)
            rows.append(row)
            print(
                "[full-order-grid] {}/{} {} phase={:.2f} J={:.1f} seed={} status={} roll={:.3f} y={:.3f}".format(
                    i + 1,
                    len(trials),
                    trial.controller_type,
                    trial.phase_target,
                    trial.impulse_target,
                    trial.seed,
                    row["trial_status"],
                    float(row["roll_peak"]),
                    float(row["lateral_deviation_max"]),
                ),
                flush=True,
            )
    finally:
        sim.close()

    write_rows(out_dir, rows)
    summary = summarize(rows)
    write_csv(out_dir / "controller_summary.csv", summary)
    with (out_dir / "controller_summary.jsonl").open("w", encoding="utf-8") as f:
        for row in summary:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
    plot_controller_summary(summary, out_dir)
    representative_report(rows, out_dir, args)
    metadata = {
        "experiment_family": "full_order_pybullet_grid",
        "simulator": "full-order A1 URDF PyBullet",
        "hardware_status": "not-hardware-tested",
        "git_commit": git_commit(),
        "command": " ".join(sys.argv),
        "controller_params": args.controller_params or str(CONFIG_DIR / "controller_params.yaml"),
        "note": "GRF/lateral bias is PyBullet link force, not a hardware WBC command.",
    }
    (out_dir / "run_metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[full-order-grid] wrote {len(rows)} trials to {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
