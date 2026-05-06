#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ast
import datetime as dt
import textwrap
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

from PIL import Image, ImageDraw, ImageFont
from pygments import lex
from pygments.lexers import PythonLexer
from pygments.token import Comment, Keyword, Name, Number, Operator, String, Token


ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "docs/control_flow_pdfs"
JP_FONT = ROOT / "docs/control_flow_pdfs/fonts/NotoSansCJKjp-Regular.otf"
if not JP_FONT.exists():
    JP_FONT = Path("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf")
MONO_FONT = Path("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf")
MONO_BOLD_FONT = Path("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf")


@dataclass(frozen=True)
class Section:
    start: int
    end: int
    title: str
    body: list[str]


@dataclass(frozen=True)
class ProgramDoc:
    path: str
    title: str
    role: str
    upstream: list[str]
    downstream: list[str]
    key_equations: list[str]
    sections: list[Section]


PROGRAMS: list[ProgramDoc] = [
    ProgramDoc(
        path="sim_pybullet/controllers.py",
        title="controllers.py: 条件付き側性化制御器",
        role="基底トロット上で alpha ゲート、左右脚群補正、stance/swing への割当を行う中核制御プログラム。",
        upstream=["controller_params.yaml", "boundary_params.yaml", "a1_boundary.margin", "a1_boundary.surrogate"],
        downstream=["full_order_a1.py", "qualified_long_horizon.py", "run_full_order_grid.py", "run_recovery_boundary_map.py", "run_ablation_study.py"],
        key_equations=[
            "s = sign(J_y_hat)",
            "A_foot = sat(kJ |J_y_hat| + kv |v_y| + kphi |phi| + kw |phi_dot|, max_lateral_foot_offset)",
            "A_td = sat(cv |v_y| + cw |phi_dot|, max_touchdown_advance)",
            "A_load = sat(lphi |phi| + lw |phi_dot|, max_grf_bias)",
            "foot_offset_G = s s_G A_foot, touchdown_advance_G = -s s_G A_td",
            "lambda_z_G = s s_G A_load, f_y_G = s s_G A_foot, lambda_z_L + lambda_z_R = 0",
        ],
        sections=[
            Section(1, 45, "定数・データ構造", ["脚名、左右脚群、チャンネルフラグ、ControllerOutput を定義する。", "以後の全ランナーはこの出力形式を使い、alpha、margin、脚別 command、contact_sequence を記録する。"]),
            Section(46, 144, "LateralizationPolicy", ["横インパルス推定、横速度、ロール角、ロール角速度から左右脚群の符号付き補正を作る。", "出力は foot_offset, touchdown_advance, lambda_z, f_y の4チャンネル。各チャンネルは YAML フラグで ablation できる。", "lambda_z は左右平均を引くため、総鉛直バイアスではなく左右差のみを作る。"]),
            Section(145, 186, "HybridStanceSwingMapper", ["sigma < 0.5 なら stance は FL+RR、sigma >= 0.5 なら FR+RL。", "stance 脚には lambda_z_bias と f_y_bias、next touchdown 脚には foot_offset_y と touchdown_advance を割り当てる。", "alpha=0 なら全脚 command は 0、alpha=1 なら group command がそのまま反映される。"]),
            Section(187, 209, "SafetyMonitor", ["roll, pitch, height, yaw, lateral deviation, contact 数を safety gate として評価する。", "実験後の recovered 判定とは別に、危険な状態を violation として切り出す。"]),
            Section(210, 256, "BaseTrotController", ["surrogate boundary から jmax を推定し、capture margin m_cap と robust margin m_rob を計算する。", "alpha は subclass が決める。計算後に policy と mapper を通して脚別 command を返す。"]),
            Section(257, 294, "Alpha の種類", ["symmetric は alpha=0、always_asymmetric は alpha=1。", "conditional は CaptureMarginGate により m_rob が小さい時だけ alpha を増やす。", "learned_alpha_conditional は学習済みモデルが揃うまで保守的 fallback であり、RL 済みとは主張しない。"]),
            Section(295, 414, "物理初期値と controller factory", ["capture point 近似から kJ_cp = safety_scale / (m sqrt(g / z_c)) を計算する。", "make_controller は全 ablation 名を解決し、未知 controller_type には明示的なエラーを返す。"]),
        ],
    ),
    ProgramDoc(
        path="sim_pybullet/full_order_a1.py",
        title="full_order_a1.py: A1 URDF PyBullet 閉ループ実験",
        role="A1 URDF の多リンクモデルを PyBullet で動かし、制御器 command を IK と simulation-only link force へ変換して評価指標を保存する。",
        upstream=["controllers.py", "controller_params.yaml", "boundary_params.yaml", "ros_ws/src/a1_description/urdf/a1_sim_no_plugins.urdf"],
        downstream=["run_full_order_grid.py", "record_full_order_video.py", "full-order 評価 CSV/JSONL/図"],
        key_equations=[
            "sigma = (t f + phase_offset) mod 1",
            "timing_shift = clamp(gait_ramp * touchdown_advance * timing_shift_scale, +/- timing_shift_limit)",
            "x_stance = 0.5 L - L local, x_swing = -0.5 L + L smoothstep(local)",
            "F_z = lambda_z_bias * vertical_force_scale_pybullet, F_y = f_y_bias * lateral_force_scale_pybullet",
            "energy_proxy = integral |tau_j qdot_j| dt",
            "J_cost = w_fail I_failed + w_roll roll_peak + w_lat lateral_dev + w_yaw yaw + w_energy energy + w_alpha integral alpha + w_cmd integral command",
        ],
        sections=[
            Section(1, 58, "設定・trial 定義", ["A1 の脚リンク、関節名、基準足先位置、FullOrderTrial を定義する。", "trial は controller, seed, phase, impulse, speed, friction, duration を保持する。"]),
            Section(59, 151, "PyBullet 初期化と URDF 読み込み", ["GUI/DIRECT を選び、重力・solver・摩擦を設定する。", "package:// パスをローカルパスへ置換して、Unitree plugin なし URDF を読み込む。"]),
            Section(152, 246, "足先軌道と IK", ["sigma と timing_shift から stance/swing を決め、足先目標を世界座標へ変換する。", "swing は smoothstep で前後移動し、sin(pi local) で足上げを作る。", "足先目標は calculateInverseKinematics により 12 関節角へ変換される。"]),
            Section(247, 279, "状態・接触取得", ["base position, orientation, velocity から roll/pitch/yaw と高さを読む。", "contact normal force を脚ごとに集計し、左右接触 impulse と stance time を作る。"]),
            Section(280, 360, "run_trial 初期化", ["制御器を make_controller で生成し、force scale, timing scale, cost weights を YAML から読む。", "roll/pitch RMS、alpha integral、contact switches、command integral などの accumulator を初期化する。"]),
            Section(361, 454, "シミュレーションループ", ["各 step で sigma, state, jy_hat を作り、controller.compute を呼ぶ。", "foot_offset/touchdown は足先目標へ、lambda_z/f_y は PyBullet link force へ変換する。", "横外乱は push_time から pulse_duration の間、base link へ外力として加える。"]),
            Section(455, 608, "評価指標と保存 row", ["recovered は safety, body height, attitude, lateral deviation, contact switches による複合判定。", "alpha_mean/max/integral、command integral、duty factor、settling time、cost_score を CSV/JSONL に残す。", "lambda_z/f_y は simulation-only link force であり、実機 WBC ではないことを notes に残す。"]),
        ],
    ),
    ProgramDoc(
        path="python/a1_experiments/qualified_long_horizon.py",
        title="qualified_long_horizon.py: 長距離 proxy qualification",
        role="1 km 通常歩行と、pre/post 距離を保証した横外乱 trial を reduced-order/proxy として大量生成する。",
        upstream=["controllers.py", "a1_boundary.boundary_grid", "controller_params.yaml", "boundary_params.yaml"],
        downstream=["run_qualified_long_horizon.py", "run_recovery_boundary_map.py", "run_ablation_study.py", "optimize_lateralization_params.py"],
        key_equations=[
            "duration = baseline_distance / speed",
            "phase_actual = (phase_target + Uniform(-0.01, 0.01)) mod 1",
            "capacity = base_capacity + alpha (1.05 + 0.80 phase_risk)",
            "margin = capacity - impulse_actual",
            "recovered = safety_pass and stable_gait_pass and stochastic_margin >= 0 and distance_qualified",
            "cost_score = I_failed*20 + 2 roll_peak + 2 lateral_deviation + yaw + 0.05 energy",
        ],
        sections=[
            Section(1, 84, "仕様と simulator 初期化", ["LongHorizonSpec が 1 km baseline、5 m pre-push、15 m post-push、姿勢・足並み gate を定義する。", "この層は reduced-order/proxy であり、full-order 物理証拠とは混ぜない。"]),
            Section(85, 122, "controller alpha と phase risk", ["controllers.py の make_controller を呼び、alpha, m_cap, m_rob, channel_flags を取得する。", "phase risk は sin 波で位相依存の弱さを proxy 化する。"]),
            Section(123, 179, "通常歩容品質 gate", ["摩擦・速度・seed から roll/pitch peak, RMS, duty factor error, phase error, foot clearance を生成する。", "stable_gait_pass は姿勢水平性と規則的 footfall の両方を満たす必要がある。"]),
            Section(180, 256, "1 km baseline simulation", ["distance, yaw drift, lateral drift, gait_cycles, contact_switches を計算する。", "baseline_qualified は safety_pass, straight_pass, distance_pass の論理積。"]),
            Section(257, 331, "外乱 trial の状態生成", ["phase_actual, impulse_actual, vy_before, roll_before を作り、alpha を計算する。", "capacity と margin に alpha の回復寄与を加え、stochastic_margin で成功/失敗の境界を表す。"]),
            Section(332, 454, "回復判定と評価指標", ["roll_peak, lateral_deviation, yaw_drift, body_height, RMS, footfall regularity を計算する。", "distance_qualified, safety_pass, stable_gait_pass, stochastic_margin >= 0 を同時に満たす時だけ recovered。"]),
            Section(455, 545, "CSV/JSONL と report", ["atomic write により途中停止で既存完成 CSV を壊さない。", "controller summary と qualified_long_horizon_report.md を生成する。"]),
        ],
    ),
    ProgramDoc(
        path="scripts/run_full_order_grid.py",
        title="run_full_order_grid.py: full-order grid runner",
        role="phase, impulse, seed, controller の格子を作り、full_order_a1.py を繰り返し実行して CSV/図/代表 replay を保存する。",
        upstream=["full_order_a1.py", "controllers.py", "best_params.yaml optional"],
        downstream=["outputs/full_order_grid/*", "代表動画・代表 replay command"],
        key_equations=[
            "phase_i = i / phase_bins or explicit phase_values",
            "trial_count = |controllers| |phases| |impulses| |seeds|",
            "recovery_rate = recovered / trials",
            "mean_metric = (1/N) sum_i metric_i",
        ],
        sections=[
            Section(1, 84, "引数・設定読み込み", ["controller params は通常 YAML から読み、best_params.yaml の bundle 形式にも対応する。", "GUI 指定時に DISPLAY が無ければ DIRECT/headless へ落とす。"]),
            Section(85, 127, "summary と図", ["controller ごとに recovery_rate, roll_peak, lateral_deviation, energy, alpha_integral を集計する。", "棒グラフを full_order_*_bar.png として保存する。"]),
            Section(128, 190, "動画 callback", ["OpenCV がある場合、PyBullet camera から mp4 を保存する。", "GUI なしでも TinyRenderer で headless 記録可能。"]),
            Section(191, 221, "trial grid 生成", ["controller, phase, impulse, seed の直積から FullOrderTrial を作る。", "各 trial は同じ speed/friction/duration/push_time を持つ。"]),
            Section(222, 294, "代表ケース抽出", ["symmetric failed / conditional recovered などの説明に使いやすいケースを自動抽出する。", "各ケースについて再実行コマンドを representative_cases.md に保存する。"]),
            Section(295, 371, "main loop", ["A1FullOrderPyBullet を一度生成し、trial ごとに reset/run_trial する。", "trials.csv/jsonl, controller_summary, metadata を出力する。"]),
        ],
    ),
    ProgramDoc(
        path="scripts/run_recovery_boundary_map.py",
        title="run_recovery_boundary_map.py: 回復境界マップ生成",
        role="reduced-order/proxy で位相・外乱強度・速度・摩擦・seed の格子を回し、controller 間の回復可能領域差を可視化する。",
        upstream=["qualified_long_horizon.py", "controllers.py", "controller_params.yaml", "boundary_params.yaml"],
        downstream=["recovery_boundary.csv", "phase_impulse_heatmap_*.png", "delta_recovery_map_*.png"],
        key_equations=[
            "phase = i / phase_bins",
            "recovery_rate(controller, phase, impulse) = recovered / trials",
            "Delta_map(A-B) = recovery_rate_A - recovery_rate_B",
            "mean_alpha_integral = (1/N) sum_i integral alpha_i dt",
        ],
        sections=[
            Section(1, 77, "入力格子と書き出し helper", ["phase, impulse, speed, friction, seed を parse し、CSV と JSONL を同時に保存する。", "git commit が無い場合は unknown として metadata に残す。"]),
            Section(78, 123, "summary", ["controller, phase, impulse ごとに recovery_rate と平均指標を作る。", "controller_summary は controller 全体の回復率と平均副作用を見るための表。"]),
            Section(124, 218, "heatmap と delta map", ["controller 別に phase-impulse heatmap を作る。", "conditional - symmetric、optimized - handtuned、learned - optimized の差分 map を作る。"]),
            Section(219, 286, "run_grid と main", ["QualifiedLongHorizonSimulator を呼んで全 trial を生成する。", "reduced_order_proxy_boundary_map と明記し、full-order と混ぜない注意を metadata に残す。"]),
        ],
    ),
    ProgramDoc(
        path="scripts/run_ablation_study.py",
        title="run_ablation_study.py: チャンネル ablation 実験",
        role="4つの側性化チャンネルの単独・除外条件を比較し、どの要素がどの程度効くかを reduced-order/proxy で調べる。",
        upstream=["qualified_long_horizon.py", "controllers.py", "controller_params.yaml"],
        downstream=["ablation_trials.csv", "ablation_summary.csv", "ablation_*_bar.png", "ablation_report.md"],
        key_equations=[
            "bootstrap CI = percentile(mean(resampled recovery labels), 2.5%, 97.5%)",
            "Cohen_d = (mean_A - mean_B) / pooled_std",
            "Cliff_delta = (#(a>b) - #(a<b)) / (|A| |B|)",
            "reference = conditional_all_channels",
        ],
        sections=[
            Section(1, 101, "条件・入出力 helper", ["default controllers に symmetric, always_asymmetric, all_channels, only/no 各チャンネル, optimized を含める。", "best_params.yaml bundle も読み込める。"]),
            Section(102, 147, "統計 helper", ["bootstrap 95% CI、Cohen's d、Cliff's delta を実装する。", "p 値を過剰主張せず、効果量と境界拡大を重視する設計。"]),
            Section(148, 213, "summary と図", ["controller ごとに recovery_rate, roll, lateral, energy, alpha, cost を集計する。", "conditional_all_channels を基準として効果量を出す。"]),
            Section(214, 290, "main 実験ループ", ["controller, phase, impulse, seed の格子を QualifiedLongHorizonSimulator で評価する。", "CSV/JSONL/図/report/metadata を outputs/ablation に保存する。"]),
        ],
    ),
    ProgramDoc(
        path="scripts/optimize_lateralization_params.py",
        title="optimize_lateralization_params.py: 少数係数最適化",
        role="手設計 baseline を残したまま、kJ, kv, kphi, timing, load, gate などの少数パラメータを random search で最適化する。",
        upstream=["qualified_long_horizon.py", "controller_params.yaml", "boundary_params.yaml"],
        downstream=["best_params.yaml", "trials.csv", "best_vs_default_report.md", "optimized_conditional"],
        key_equations=[
            "theta = [kJ, kv, kphi, kw, cv, cw, lphi, lw, max_*, delta_on, delta_off, alpha_smoothing]",
            "constraint: delta_off > delta_on",
            "score = 10(1-recovery_rate) + 2 roll + 2 lateral + yaw + 0.05 energy + 0.2 alpha + 20 fall_rate + 5 nominal_penalty",
            "nominal_penalty = |final_y| + yaw_drift + 0.01 energy_proxy",
        ],
        sections=[
            Section(1, 79, "探索範囲と sample", ["PARAM_RANGES が探索対象の上限下限を定義する。", "delta_off <= delta_on になった場合は制約を満たすよう補正する。"]),
            Section(80, 123, "目的関数 evaluate", ["phase と impulse の小格子で optimized_conditional を評価する。", "外乱なし baseline で lateral drift, yaw, energy を罰し、常時非対称化で強く見せることを防ぐ。"]),
            Section(124, 201, "random search と保存", ["default と各 random trial を比較し、score 最小の params を best_params.yaml に保存する。", "proxy 最適化結果は full-order PyBullet で再評価する必要がある。"]),
        ],
    ),
    ProgramDoc(
        path="envs/lateralization_alpha_env.py",
        title="lateralization_alpha_env.py: optional alpha-gate RL scaffold",
        role="RL を入れる場合でも関節角を直接学習せず、alpha in [0,1] だけを学習するための reduced-order scaffold。",
        upstream=["controllers.py の物理チャンネル設計", "rl_method.md"],
        downstream=["train_alpha_policy.py", "evaluate_alpha_policy.py", "learned_alpha_conditional optional"],
        key_equations=[
            "obs = [sigma, sin(2pi sigma), cos(2pi sigma), jy_hat, vy, phi, phi_dot, m_cap, m_rob, speed, friction]",
            "action: alpha = clip(action, 0, 1)",
            "required_alpha_proxy = clip(-m_rob / 4, 0, 1)",
            "reward = r_recovered - c_fall I_failed - c_roll roll - c_lateral lateral - c_yaw yaw - c_energy energy - c_alpha alpha - c_nominal alpha_nominal",
        ],
        sections=[
            Section(1, 35, "config と optional gymnasium", ["gymnasium が無くても import できるようにし、optional RL として扱う。", "報酬重みは AlphaEnvConfig にまとめる。"]),
            Section(36, 84, "観測生成", ["sigma, jy, vy, phi, phi_dot, margin を1 episode 用に sample する。", "m_cap と m_rob を観測に入れ、alpha gate が recovery margin を見られるようにする。"]),
            Section(85, 129, "step と報酬", ["action は必ず [0,1] に clip する。", "外乱なし nominal では alpha を小さく保つ罰を強め、外乱時は回復 proxy を重視する。", "これは scaffold であり、full-order や実機の学習済み証拠ではない。"]),
        ],
    ),
]


def load_font(path: Path, size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(path), size)


def token_color(token_type: Token) -> tuple[int, int, int]:
    if token_type in Comment or token_type is Comment:
        return (85, 110, 85)
    if token_type in Keyword or token_type is Keyword:
        return (0, 65, 165)
    if token_type in String or token_type is String:
        return (150, 60, 20)
    if token_type in Number or token_type is Number:
        return (120, 45, 160)
    if token_type in Name.Function:
        return (95, 50, 145)
    if token_type in Name.Class:
        return (20, 95, 130)
    if token_type in Name.Builtin:
        return (0, 120, 120)
    if token_type in Operator:
        return (90, 90, 90)
    return (28, 31, 35)


def wrap_text(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, max_width: int) -> list[str]:
    lines: list[str] = []
    for para in text.split("\n"):
        if not para:
            lines.append("")
            continue
        current = ""
        for char in para:
            candidate = current + char
            if current and draw.textlength(candidate, font=font) > max_width:
                lines.append(current)
                current = char
            else:
                current = candidate
        lines.append(current)
    return lines


def section_for_range(doc: ProgramDoc, start: int, end: int) -> list[Section]:
    sections = [s for s in doc.sections if not (s.end < start or s.start > end)]
    if not sections:
        sections = [doc.sections[0]]
    return sections


def crop_to_width(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.FreeTypeFont, max_width: int) -> str:
    if draw.textlength(text, font=font) <= max_width:
        return text
    ellipsis = "..."
    while text and draw.textlength(text + ellipsis, font=font) > max_width:
        text = text[:-1]
    return text + ellipsis


def draw_python_line(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    line: str,
    font: ImageFont.FreeTypeFont,
    max_width: int,
) -> None:
    cropped = crop_to_width(draw, line.expandtabs(4).rstrip("\n"), font, max_width)
    cursor = x
    lexer = PythonLexer()
    for token_type, value in lex(cropped, lexer):
        value = value.replace("\n", "")
        if not value:
            continue
        draw.text((cursor, y), value, font=font, fill=token_color(token_type))
        cursor += int(draw.textlength(value, font=font))


def draw_panel_header(draw: ImageDraw.ImageDraw, xy: tuple[int, int, int, int], title: str, font: ImageFont.FreeTypeFont) -> None:
    x0, y0, x1, y1 = xy
    draw.rounded_rectangle(xy, radius=8, fill=(232, 238, 246), outline=(165, 178, 196), width=2)
    draw.text((x0 + 14, y0 + 9), title, font=font, fill=(25, 45, 70))


def draw_explanation(
    draw: ImageDraw.ImageDraw,
    doc: ProgramDoc,
    sections: list[Section],
    box: tuple[int, int, int, int],
    fonts: dict[str, ImageFont.FreeTypeFont],
    page_index: int,
    page_count: int,
) -> None:
    x0, y0, x1, y1 = box
    width = x1 - x0 - 28
    y = y0 + 14
    draw.text((x0 + 14, y), "処理フロー解説", font=fonts["h2"], fill=(20, 45, 80))
    y += 42
    if page_index == 0:
        for label, values in [("入力依存", doc.upstream), ("出力・利用先", doc.downstream)]:
            draw.text((x0 + 14, y), label, font=fonts["bold"], fill=(80, 65, 30))
            y += 29
            for line in wrap_text(draw, " / ".join(values), fonts["body"], width):
                draw.text((x0 + 22, y), line, font=fonts["body"], fill=(35, 35, 35))
                y += 25
            y += 8
    for section in sections:
        if y > y1 - 180:
            break
        draw.rounded_rectangle((x0 + 8, y, x1 - 8, y + 38), radius=6, fill=(248, 242, 228), outline=(215, 196, 150), width=1)
        draw.text((x0 + 18, y + 7), f"{section.title}  (lines {section.start}-{section.end})", font=fonts["bold"], fill=(70, 55, 20))
        y += 50
        for bullet in section.body:
            wrapped = wrap_text(draw, bullet, fonts["body"], width - 30)
            for i, line in enumerate(wrapped):
                prefix = "・" if i == 0 else "  "
                draw.text((x0 + 14, y), prefix + line, font=fonts["body"], fill=(30, 30, 30))
                y += 26
        y += 10
    if y < y1 - 210:
        draw.text((x0 + 14, y), "主要数式", font=fonts["h2"], fill=(20, 45, 80))
        y += 39
        for eq in doc.key_equations:
            if y > y1 - 55:
                break
            for line in wrap_text(draw, eq, fonts["eq"], width):
                draw.text((x0 + 22, y), line, font=fonts["eq"], fill=(35, 55, 95))
                y += 24
            y += 5
    draw.text((x1 - 155, y1 - 32), f"{page_index + 1} / {page_count}", font=fonts["small"], fill=(90, 90, 90))


def draw_code_page(
    doc: ProgramDoc,
    lines: list[str],
    start_line: int,
    end_line: int,
    page_index: int,
    page_count: int,
    fonts: dict[str, ImageFont.FreeTypeFont],
) -> Image.Image:
    image = Image.new("RGB", (2572, 1819), (255, 255, 255))
    draw = ImageDraw.Draw(image)
    margin = 54
    header_h = 92
    footer_h = 38
    gap = 34
    left_w = 1440
    right_w = 2572 - 2 * margin - gap - left_w
    top = margin + header_h
    bottom = 1819 - margin - footer_h
    code_box = (margin, top, margin + left_w, bottom)
    explain_box = (margin + left_w + gap, top, margin + left_w + gap + right_w, bottom)

    draw.rectangle((0, 0, 2572, 1819), fill=(255, 255, 255))
    draw.text((margin, 32), doc.title, font=fonts["title"], fill=(15, 38, 70))
    draw.text((margin, 72), f"{doc.path}  lines {start_line}-{end_line}", font=fonts["small"], fill=(85, 85, 85))
    for line in wrap_text(draw, doc.role, fonts["body"], 1200)[:2]:
        draw.text((1030, 42), line, font=fonts["body"], fill=(50, 50, 50))
        break

    draw.rounded_rectangle(code_box, radius=10, fill=(249, 250, 252), outline=(180, 190, 205), width=2)
    draw.rounded_rectangle(explain_box, radius=10, fill=(253, 253, 251), outline=(190, 190, 178), width=2)
    draw_panel_header(draw, (code_box[0], code_box[1] - 43, code_box[2], code_box[1] - 3), "左列: 元プログラム Python source", fonts["bold"])
    draw_panel_header(draw, (explain_box[0], explain_box[1] - 43, explain_box[2], explain_box[1] - 3), "右列: 処理内容・数式・依存関係", fonts["bold"])

    y = code_box[1] + 16
    line_h = 21
    num_x = code_box[0] + 14
    code_x = code_box[0] + 82
    max_code_width = code_box[2] - code_x - 14
    for line_no in range(start_line, end_line + 1):
        line = lines[line_no - 1]
        draw.text((num_x, y), f"{line_no:4d}", font=fonts["code"], fill=(130, 130, 130))
        draw_python_line(draw, code_x, y, line, fonts["code"], max_code_width)
        y += line_h
    active_sections = section_for_range(doc, start_line, end_line)
    draw_explanation(draw, doc, active_sections, explain_box, fonts, page_index, page_count)
    draw.text((margin, 1778), "Generated control-flow appendix. Simulation-only code; hardware transfer requires separate WBC/QP/safety validation.", font=fonts["small"], fill=(110, 110, 110))
    return image


def render_program(doc: ProgramDoc, out_dir: Path) -> Path:
    source_path = ROOT / doc.path
    lines = source_path.read_text(encoding="utf-8").splitlines()
    fonts = {
        "title": load_font(JP_FONT, 30),
        "h2": load_font(JP_FONT, 24),
        "bold": load_font(JP_FONT, 20),
        "body": load_font(JP_FONT, 18),
        "eq": load_font(MONO_FONT, 16),
        "small": load_font(JP_FONT, 15),
        "code": load_font(MONO_FONT, 14),
    }
    lines_per_page = 70
    ranges = [(i + 1, min(i + lines_per_page, len(lines))) for i in range(0, len(lines), lines_per_page)]
    pages = [
        draw_code_page(doc, lines, start, end, idx, len(ranges), fonts)
        for idx, (start, end) in enumerate(ranges)
    ]
    pdf_path = out_dir / f"{Path(doc.path).stem}_control_flow.pdf"
    pages[0].save(pdf_path, "PDF", resolution=220.0, save_all=True, append_images=pages[1:])
    return pdf_path


def draw_overview(programs: list[ProgramDoc], out_dir: Path) -> Path:
    fonts = {
        "title": load_font(JP_FONT, 34),
        "h2": load_font(JP_FONT, 24),
        "bold": load_font(JP_FONT, 20),
        "body": load_font(JP_FONT, 17),
        "small": load_font(JP_FONT, 14),
        "eq": load_font(MONO_FONT, 16),
    }
    image = Image.new("RGB", (2572, 1819), (255, 255, 255))
    draw = ImageDraw.Draw(image)
    draw.text((70, 40), "主要制御プログラム依存関係 Overview", font=fonts["title"], fill=(15, 38, 70))
    draw.text((70, 92), "左から右へ: 設定・制御器 -> proxy/full-order 実験 -> 解析成果物", font=fonts["body"], fill=(70, 70, 70))
    boxes = {
        "config": (80, 210, 430, 360, "YAML config\ncontroller_params\nboundary_params"),
        "controllers": (560, 190, 1040, 380, "controllers.py\nalpha gate\n4-channel policy\nmapper"),
        "qualified": (1210, 135, 1720, 310, "qualified_long_horizon.py\n1 km baseline\nproxy disturbance"),
        "full": (1210, 390, 1720, 565, "full_order_a1.py\nA1 URDF PyBullet\nIK + link force"),
        "boundary": (1870, 90, 2400, 245, "run_recovery_boundary_map.py\nphase-impulse heatmaps"),
        "ablation": (1870, 305, 2400, 460, "run_ablation_study.py\nchannel ablation"),
        "optim": (1870, 520, 2400, 675, "optimize_lateralization_params.py\nbest_params.yaml"),
        "fullgrid": (1870, 735, 2400, 890, "run_full_order_grid.py\nfull-order re-evaluation"),
        "rl": (560, 520, 1040, 675, "lateralization_alpha_env.py\noptional alpha-only RL"),
    }
    for key, (x0, y0, x1, y1, label) in boxes.items():
        fill = (238, 246, 255) if key in {"controllers", "full"} else (248, 248, 242)
        draw.rounded_rectangle((x0, y0, x1, y1), radius=16, fill=fill, outline=(120, 145, 180), width=3)
        y = y0 + 18
        for line in label.split("\n"):
            draw.text((x0 + 18, y), line, font=fonts["bold"] if y == y0 + 18 else fonts["body"], fill=(25, 45, 70))
            y += 34

    def arrow(a: str, b: str, label: str = "") -> None:
        ax0, ay0, ax1, ay1, _ = boxes[a]
        bx0, by0, bx1, by1, _ = boxes[b]
        start = (ax1, (ay0 + ay1) // 2)
        end = (bx0, (by0 + by1) // 2)
        draw.line((start, end), fill=(80, 100, 130), width=5)
        draw.polygon([(end[0], end[1]), (end[0] - 18, end[1] - 10), (end[0] - 18, end[1] + 10)], fill=(80, 100, 130))
        if label:
            mx = (start[0] + end[0]) // 2
            my = (start[1] + end[1]) // 2 - 28
            draw.text((mx - 80, my), label, font=fonts["small"], fill=(70, 70, 70))

    arrow("config", "controllers")
    arrow("controllers", "qualified")
    arrow("controllers", "full")
    arrow("qualified", "boundary")
    arrow("qualified", "ablation")
    arrow("qualified", "optim")
    arrow("optim", "fullgrid", "best_params")
    arrow("full", "fullgrid")
    arrow("controllers", "rl", "alpha only")
    arrow("rl", "fullgrid", "optional")

    y = 980
    draw.text((80, y), "共通の制御式", font=fonts["h2"], fill=(20, 45, 80))
    y += 45
    equations = [
        "s = sign(J_y_hat)",
        "A_foot = sat(kJ |J_y_hat| + kv |v_y| + kphi |phi| + kw |phi_dot|, max_lateral_foot_offset)",
        "A_td = sat(cv |v_y| + cw |phi_dot|, max_touchdown_advance)",
        "A_load = sat(lphi |phi| + lw |phi_dot|, max_grf_bias)",
        "foot_offset_G = s s_G A_foot, touchdown_advance_G = -s s_G A_td",
        "lambda_z_G = s s_G A_load, f_y_G = s s_G A_foot, lambda_z_L + lambda_z_R = 0",
    ]
    for eq in equations:
        draw.text((105, y), eq, font=fonts["eq"], fill=(35, 55, 95))
        y += 34
    y += 28
    notes = [
        "full_order_a1.py では foot_offset/touchdown は IK 足先目標へ、lambda_z/f_y は PyBullet applyExternalForce へ変換される。",
        "lambda_z/f_y は simulation-only link force であり、実機 WBC ではない。",
        "qualified_long_horizon.py は探索・境界・長距離 qualification 用 proxy。full-order PyBullet と平均を混ぜない。",
        "optimized_conditional は best_params.yaml を読み込んだ再評価対象。proxy 最適化だけで物理結論を出さない。",
    ]
    for note in notes:
        for line in wrap_text(draw, "・" + note, fonts["body"], 2350):
            draw.text((90, y), line, font=fonts["body"], fill=(30, 30, 30))
            y += 30
    draw.text((80, 1765), f"Generated {dt.datetime.now().isoformat(timespec='seconds')}", font=fonts["small"], fill=(110, 110, 110))
    pdf_path = out_dir / "00_dependency_overview.pdf"
    image.save(pdf_path, "PDF", resolution=220.0)
    return pdf_path


def write_index(paths: list[Path], out_dir: Path) -> None:
    lines = [
        "# Control Flow PDF Index",
        "",
        "主要制御プログラムについて、左列に元 Python source、右列に処理内容・数式・依存関係を並べた PDF です。",
        "",
        "生成コマンド:",
        "",
        "```bash",
        "python3 scripts/generate_control_flow_pdfs.py",
        "```",
        "",
        "PDF:",
        "",
    ]
    for path in paths:
        lines.append(f"- [{path.name}]({path.name})")
    lines.extend(
        [
            "",
            "注意: `lambda_z_bias` と `f_y_bias` は PyBullet の simulation-only link force であり、実機 WBC/GRF 制御ではありません。",
            "注意: reduced-order/proxy の結果は探索・傾向確認用であり、full-order PyBullet 結果と混ぜて平均しないでください。",
        ]
    )
    (out_dir / "index.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate two-column code/explanation PDFs for core control programs.")
    parser.add_argument("--output-dir", default=str(OUT_DIR))
    args = parser.parse_args()
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [draw_overview(PROGRAMS, out_dir)]
    for doc in PROGRAMS:
        pdf = render_program(doc, out_dir)
        paths.append(pdf)
        print(f"[control-flow-pdf] wrote {pdf}")
    write_index(paths, out_dir)
    print(f"[control-flow-pdf] wrote index {out_dir / 'index.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
