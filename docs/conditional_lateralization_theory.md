# Conditional Lateralization Theory

## 研究の位置づけ

本研究は「新しい非対称歩容そのもの」を提案するものではない。基底歩容は対称トロットであり、横外乱を受けて回復余裕が小さくなった場合に限り、左右脚群へ符号付きの補正を加える条件付き左右非対称回復制御である。

既存研究の foot placement、phase modulation、ground reaction force / WBC、MPC、RL は、それぞれ本研究の構成要素と関係する。本研究の特徴は、それらを外乱方向、外乱強度、歩行位相、横速度、ロール状態に基づく少数の物理チャンネルとして明示化し、アブレーション可能にした点にある。

本研究の新規性は，足先配置，位相調整，地面反力配分といった既知要素を個別に用いる点ではなく，対称トロットを基底歩容として維持したまま，横外乱インパルス，トロット位相，横速度，ロール角，ロール角速度に基づいて，足先横位置，接地時期，鉛直荷重，横方向力を左右脚群で符号付きに分化し，回復余裕が小さい場合にのみ発動する条件付き側性化制御として統合・比較検証する点にある．

## 物理背景

横インパルス `J_y` により、重心横速度は次のように変化する。

```text
Delta v_y = J_y / m
```

線形倒立振子近似における capture point は次式で表される。

```text
omega0 = sqrt(g / z_c)
xi_y = y + v_y / omega0
```

したがって横速度変化が capture point へ与える影響は、

```text
Delta xi_y = Delta v_y / omega0 = J_y / (m omega0)
```

である。足先横オフセットは、この `Delta xi_y` を支持多角形側へ戻すための幾何学的補正として解釈できる。ただし実機では脚可動域、自己干渉、滑り、トルク制限があるため、必ず `max_lateral_foot_offset` で飽和させる。

支持幅 `b`、重心高さ `h` とすると、単純化した横加速度余裕はおおよそ次で見積もられる。

```text
a_y,max ~= g b / h
```

鉛直荷重差はロール復元モーメントに寄与する。

```text
tau_x ~= sum_i (y_i - y_com) F_z,i
```

横力は横運動量を直接打ち消す。

```text
Delta v_y = (1 / m) integral F_y dt
```

接地前倒しは、反力を使い始める時刻を早める補正である。これは新たな歩容周期を作るというより、次に接地する脚の phase を小さく前倒しする局所的な timing modulation として扱う。

条件付き `alpha` ゲートは、常時非対称化による蛇行、yaw drift、エネルギー増加を避けるための発動量である。通常時は `alpha` を 0 に近く保ち、外乱時に recovery margin が小さくなったときのみ 1 に近づける。

## 実装式

`LateralizationPolicy` は、外乱推定 `J_y_hat`、横速度 `v_y`、ロール角 `phi`、ロール角速度 `phi_dot` から左右脚群の補正量を作る。

```text
s = sign(J_y_hat)

A_foot = sat(
    kJ |J_y_hat| + kv |v_y| + kphi |phi| + kw |phi_dot|,
    max_lateral_foot_offset
)

A_td = sat(
    cv |v_y| + cw |phi_dot|,
    max_touchdown_advance
)

A_load = sat(
    lphi |phi| + lw |phi_dot|,
    max_grf_bias
)
```

左右脚群 `G in {L, R}` に対して `s_L = +1`, `s_R = -1` とおく。

```text
foot_offset_G       =  s * s_G * A_foot
touchdown_advance_G = -s * s_G * A_td
lambda_z_G          =  s * s_G * A_load
f_y_G               =  s * s_G * A_foot
```

鉛直荷重バイアスは左右平均を差し引き、常に

```text
lambda_z_L + lambda_z_R = 0
```

を満たす。これは左右差を作るためのバイアスであり、総鉛直力を増やす命令ではない。

`HybridStanceSwingMapper` は、stance 脚へ `lambda_z_bias` と `f_y_bias` を割り当て、次に接地する脚へ `foot_offset_y` と `touchdown_advance` を割り当てる。これにより、接地中の脚は力チャンネル、次接地脚は足先配置・接地時期チャンネルを担う。

## Alpha の種類

```text
symmetric:
    alpha = 0

always_asymmetric:
    alpha = 1

conditional:
    alpha = gate(m_rob)

conditional_all_channels:
    alpha = gate(m_rob), all four channels enabled

optimized_conditional:
    optimized gains and gate parameters, all four channels enabled

learned_alpha_conditional:
    alpha = pi_theta(obs)
```

現時点の `learned_alpha_conditional` は安全な実装フックであり、保存済みモデルと評価結果が揃うまでは「強化学習済み」と記述してはならない。

## Capture Point 由来の初期ゲイン

横インパルスから足先横オフセットへの初期値は、capture point 近似から次のように置ける。

```text
kJ_cp = safety_scale / (m omega0)
omega0 = sqrt(g / z_c)
```

この値は「手設計ゲインの物理的な初期候補」であり、最終値ではない。A1 相当モデルでは脚可動域と安全性のため、必ず `max_lateral_foot_offset` で飽和させる。

## 実験上の区別

full-order PyBullet は A1 URDF の多リンクモデル上で制御器を閉ループ実行する。これは本研究の simulation-only な物理検証の中心証拠である。

一方、qualified long horizon / reduced-order proxy は探索、条件設計、傾向確認、高速な境界マップ作成のための評価である。proxy の結果を full-order PyBullet 結果と混ぜて平均してはならない。proxy で最適化したパラメータは、必ず full-order PyBullet で再評価する。

## 限界

PyBullet の `applyExternalForce` による `lambda_z_bias` と `f_y_bias` は simulation-only link force である。これは実機 WBC、QP 接触力制御、Unitree SDK の地面反力指令ではない。

実機へ移行するには、少なくとも foot placement / touchdown timing を実機で安全に扱う経路、または `tau = J(q)^T F` や WBC/QP による接触力制御が必要である。

係数最適化はシミュレーション条件に依存する。少数 seed や単一摩擦条件で改善しても、一般的な頑健性を主張してはならない。

本リポジトリは現在 `not-hardware-tested` であり、実機 A1 で検証済みとは書いてはならない。
