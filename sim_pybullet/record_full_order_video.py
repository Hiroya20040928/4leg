#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "sim_pybullet"))

from full_order_a1 import A1FullOrderPyBullet, FullOrderTrial, default_configs


def str_to_bool(value: str) -> bool:
    return str(value).lower() not in {"0", "false", "no", "off"}


def main() -> int:
    parser = argparse.ArgumentParser(description="Record one full-order A1 PyBullet trial to MP4.")
    parser.add_argument("--output", default="reports/videos/full_order_conditional_phase075_J2.mp4")
    parser.add_argument("--controller", default="conditional", choices=["symmetric", "always_asymmetric", "conditional"])
    parser.add_argument("--phase", type=float, default=0.75)
    parser.add_argument("--impulse", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=0.35)
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--duration", type=float, default=3.2)
    parser.add_argument("--push-time", type=float, default=1.0)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--gui", default="0")
    parser.add_argument("--realtime", action="store_true")
    args = parser.parse_args()

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(output), fourcc, float(args.fps), (int(args.width), int(args.height)))
    if not writer.isOpened():
        raise RuntimeError(f"Could not open video writer for {output}")

    controller_params, boundary_params = default_configs()
    sim = A1FullOrderPyBullet(gui=str_to_bool(args.gui))
    frame_interval = max(1, int(round((1.0 / sim.timestep) / float(args.fps))))
    frame_count = 0

    def capture_frame(env: A1FullOrderPyBullet, step: int, t: float, state: dict) -> None:
        nonlocal frame_count
        if step % frame_interval != 0:
            return
        p = env.p
        pos = state["pos"]
        target = [float(pos[0]) + 0.20, float(pos[1]), 0.24]
        view = p.computeViewMatrixFromYawPitchRoll(
            cameraTargetPosition=target,
            distance=1.65,
            yaw=38.0,
            pitch=-22.0,
            roll=0.0,
            upAxisIndex=2,
            physicsClientId=env.client,
        )
        proj = p.computeProjectionMatrixFOV(
            fov=55.0,
            aspect=float(args.width) / float(args.height),
            nearVal=0.02,
            farVal=20.0,
            physicsClientId=env.client,
        )
        renderer = p.ER_BULLET_HARDWARE_OPENGL if env.gui_used else p.ER_TINY_RENDERER
        _, _, rgba, _, _ = p.getCameraImage(
            int(args.width),
            int(args.height),
            viewMatrix=view,
            projectionMatrix=proj,
            renderer=renderer,
            physicsClientId=env.client,
        )
        image = np.asarray(rgba, dtype=np.uint8).reshape((int(args.height), int(args.width), 4))
        bgr = cv2.cvtColor(image[:, :, :3], cv2.COLOR_RGB2BGR)
        text = (
            f"{args.controller}  phase={args.phase:.2f}  J={args.impulse:.1f} Ns  "
            f"t={t:.2f}s  x={float(pos[0]):.2f}m  y={float(pos[1]):.2f}m"
        )
        cv2.putText(bgr, text, (28, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.82, (20, 20, 20), 5, cv2.LINE_AA)
        cv2.putText(bgr, text, (28, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.82, (245, 245, 245), 2, cv2.LINE_AA)
        writer.write(bgr)
        frame_count += 1

    trial = FullOrderTrial(
        trial_id="video_trial",
        controller_type=args.controller,
        seed=500001,
        phase_target=float(args.phase) % 1.0,
        impulse_target=max(0.0, float(args.impulse)),
        speed=max(0.0, float(args.speed)),
        friction=float(args.friction),
        duration=max(sim.timestep, float(args.duration)),
        push_time=max(0.0, float(args.push_time)),
    )

    try:
        row = sim.run_trial(
            trial,
            controller_params,
            boundary_params,
            frame_callback=capture_frame,
            realtime=bool(args.realtime),
        )
    finally:
        sim.close()
        writer.release()

    metadata = dict(row)
    metadata["video_file"] = str(output)
    metadata["frames"] = frame_count
    metadata["fps"] = float(args.fps)
    metadata["resolution"] = [int(args.width), int(args.height)]
    metadata_path = output.with_suffix(".json")
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[video] wrote {output} ({frame_count} frames)")
    print(f"[video] wrote {metadata_path}")
    print(
        "[video] status={trial_status}; failure={failure_reason}; final_x={final_x:.3f}; "
        "final_y={final_y:.3f}; gui_used={gui_used}".format(**row)
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
