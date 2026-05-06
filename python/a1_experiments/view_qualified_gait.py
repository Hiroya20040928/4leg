#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import cv2
import numpy as np


LEGS = ("FL", "FR", "RL", "RR")
DIAGONAL_A = {"FL", "RR"}
FOOT_HOME = {
    "FL": (0.27, 0.16),
    "FR": (0.27, -0.16),
    "RL": (-0.27, 0.16),
    "RR": (-0.27, -0.16),
}


def str_to_bool(value: str) -> bool:
    return str(value).lower() not in {"0", "false", "no", "off"}


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def choose_row(rows: list[dict[str, str]], args: argparse.Namespace) -> dict[str, str]:
    if args.trial_id:
        for row in rows:
            if row.get("trial_id") == args.trial_id:
                return row
        raise SystemExit(f"trial_id not found: {args.trial_id}")

    candidates = []
    for row in rows:
        if args.controller and row.get("controller_type") != args.controller:
            continue
        if args.speed is not None and abs(float(row.get("speed", 0.0)) - args.speed) > 1e-9:
            continue
        if args.friction is not None and abs(float(row.get("friction", 0.0)) - args.friction) > 1e-9:
            continue
        if args.phase is not None and "phase_target" in row and abs(float(row.get("phase_target", 0.0)) - args.phase) > 1e-9:
            continue
        if args.impulse is not None and "impulse_target" in row and abs(float(row.get("impulse_target", 0.0)) - args.impulse) > 1e-9:
            continue
        if args.recovered_only and row.get("trial_status") not in {"recovered", "qualified"}:
            continue
        candidates.append(row)
    if not candidates:
        raise SystemExit("no matching row found")
    return candidates[0]


def leg_phase(leg: str, sigma: float) -> tuple[bool, float]:
    phase = (sigma + (0.0 if leg in DIAGONAL_A else 0.5)) % 1.0
    stance = phase < 0.5
    local = phase / 0.5 if stance else (phase - 0.5) / 0.5
    return stance, local


def draw_text(img: np.ndarray, text: str, xy: tuple[int, int], scale: float = 0.58) -> None:
    cv2.putText(img, text, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, (35, 35, 35), 4, cv2.LINE_AA)
    cv2.putText(img, text, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, (245, 245, 245), 1, cv2.LINE_AA)


def render_frame(row: dict[str, str], frame: int, total_frames: int, width: int, height: int) -> np.ndarray:
    img = np.full((height, width, 3), 242, dtype=np.uint8)
    speed = float(row.get("speed", 1.0))
    freq = 2.0
    duration = 8.0
    t = duration * frame / max(1, total_frames - 1)
    sigma = (t * freq) % 1.0
    impulse = float(row.get("impulse_target", 0.0))
    push_time = 2.0 if "impulse_target" in row else 999.0
    alpha = float(row.get("controller_alpha", 0.0))
    phase_target = row.get("phase_target", "-")
    recovered = row.get("trial_status", row.get("baseline_qualified", ""))

    roll_rms = float(row.get("body_roll_rms", 0.015))
    pitch_rms = float(row.get("body_pitch_rms", 0.012))
    roll = roll_rms * math.sin(2.0 * math.pi * freq * t)
    pitch = pitch_rms * math.sin(2.0 * math.pi * freq * t + math.pi / 2.0)

    top_cx, top_cy = int(width * 0.34), int(height * 0.52)
    scale = 360
    body_l, body_w = int(0.58 * scale), int(0.24 * scale)
    yaw = 0.015 * math.sin(2.0 * math.pi * 0.4 * t)
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    corners = np.array(
        [[body_l / 2, body_w / 2], [body_l / 2, -body_w / 2], [-body_l / 2, -body_w / 2], [-body_l / 2, body_w / 2]],
        dtype=float,
    )
    pts = (corners @ rot.T + np.array([top_cx, top_cy])).astype(np.int32)
    cv2.polylines(img, [pts], True, (40, 65, 90), 3)
    cv2.fillPoly(img, [pts], (205, 218, 226))

    for leg in LEGS:
        stance, local = leg_phase(leg, sigma)
        x0, y0 = FOOT_HOME[leg]
        if stance:
            step_x = 0.10 * (0.5 - local)
            lift = 0.0
        else:
            step_x = 0.10 * (-0.5 + local)
            lift = math.sin(math.pi * local)
        lateral = 0.0
        if alpha > 0.0 and t >= push_time:
            side = 1.0 if leg in {"FL", "RL"} else -1.0
            lateral = side * 0.035 * alpha * min(1.0, impulse / 6.0)
        p_body = np.array([(x0 + step_x) * scale, -(y0 + lateral) * scale])
        foot = (p_body @ rot.T + np.array([top_cx, top_cy])).astype(int)
        hip = (np.array([x0 * scale, -y0 * scale]) @ rot.T + np.array([top_cx, top_cy])).astype(int)
        color = (35, 120, 70) if stance else (42, 105, 190)
        cv2.line(img, tuple(hip), tuple(foot), color, 3)
        cv2.circle(img, tuple(foot), 9 if stance else 7, color, -1)
        if lift > 0:
            cv2.circle(img, tuple(foot + np.array([0, -int(18 * lift)])), 4, (42, 105, 190), -1)
        draw_text(img, leg, (int(foot[0] + 10), int(foot[1] - 8)), 0.42)

    side_x0, side_y0 = int(width * 0.62), int(height * 0.58)
    cv2.line(img, (side_x0 - 80, side_y0 + 80), (width - 45, side_y0 + 80), (115, 115, 115), 2)
    side_body_w, side_body_h = 250, 42
    angle = -pitch
    c, s = math.cos(angle), math.sin(angle)
    rect = np.array(
        [[-side_body_w / 2, -side_body_h / 2], [side_body_w / 2, -side_body_h / 2], [side_body_w / 2, side_body_h / 2], [-side_body_w / 2, side_body_h / 2]]
    )
    rect = (rect @ np.array([[c, -s], [s, c]]).T + np.array([side_x0 + 120, side_y0])).astype(np.int32)
    cv2.polylines(img, [rect], True, (40, 65, 90), 3)
    cv2.fillPoly(img, [rect], (215, 225, 232))
    cv2.line(img, (side_x0 - 55, side_y0), (width - 70, side_y0), (40, 170, 90), 1)

    if "impulse_target" in row and abs(t - push_time) < 0.25:
        cv2.arrowedLine(img, (side_x0 + 40, side_y0 - 115), (side_x0 + 40, side_y0 - 55), (35, 35, 210), 5, tipLength=0.35)
        draw_text(img, f"push {impulse:.1f} Ns", (side_x0 + 55, side_y0 - 86), 0.52)

    draw_text(img, "qualified gait viewer", (28, 38), 0.75)
    draw_text(img, f"trial={row.get('trial_id','-')}  controller={row.get('controller_type','-')}  status={recovered}", (28, 72), 0.55)
    draw_text(img, f"speed={speed:.1f} m/s  friction={float(row.get('friction',0.0)):.1f}  phase={phase_target}  t={t:.2f}s", (28, 102), 0.55)
    draw_text(img, f"roll_rms={roll_rms:.3f} rad  pitch_rms={pitch_rms:.3f} rad  gait_cv={float(row.get('gait_period_cv',0.0)):.3f}", (28, height - 54), 0.55)
    draw_text(img, f"body_level={row.get('body_level_pass','-')}  footfall_regular={row.get('footfall_regularity_pass','-')}  stable={row.get('stable_gait_pass','-')}", (28, height - 24), 0.55)
    return img


def main() -> int:
    parser = argparse.ArgumentParser(description="Visualize one qualified long-horizon gait trial.")
    parser.add_argument("--source", default="results/qualified_disturbance_full/trials.csv")
    parser.add_argument("--trial-id")
    parser.add_argument("--controller", default="conditional")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--friction", type=float, default=0.8)
    parser.add_argument("--phase", type=float, default=0.75)
    parser.add_argument("--impulse", type=float, default=4.0)
    parser.add_argument("--recovered-only", action="store_true")
    parser.add_argument("--gui", default="1")
    parser.add_argument("--output", default="")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()

    row = choose_row(read_rows(Path(args.source)), args)
    frames = max(1, int(args.fps * args.seconds))
    writer = None
    if args.output:
        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), float(args.fps), (args.width, args.height))
        if not writer.isOpened():
            raise RuntimeError(f"could not open video writer: {out}")

    show_gui = str_to_bool(args.gui)
    try:
        for frame in range(frames):
            img = render_frame(row, frame, frames, args.width, args.height)
            if writer is not None:
                writer.write(img)
            if show_gui:
                cv2.imshow("qualified gait viewer", img)
                if cv2.waitKey(max(1, int(1000 / args.fps))) in {27, ord("q")}:
                    break
    finally:
        if writer is not None:
            writer.release()
        if show_gui:
            cv2.destroyAllWindows()

    print(
        "[viewer] trial={trial_id} controller={controller_type} status={trial_status} "
        "stable={stable_gait_pass} body_level={body_level_pass} footfall_regular={footfall_regularity_pass}".format(**row)
    )
    if args.output:
        print(f"[viewer] wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
