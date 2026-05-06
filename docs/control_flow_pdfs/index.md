# Control Flow PDF Index

主要制御プログラムについて、左列に元 Python source、右列に処理内容・数式・依存関係を並べた PDF です。

生成コマンド:

```bash
python3 scripts/generate_control_flow_pdfs.py
```

PDF:

- [00_dependency_overview.pdf](00_dependency_overview.pdf)
- [controllers_control_flow.pdf](controllers_control_flow.pdf)
- [full_order_a1_control_flow.pdf](full_order_a1_control_flow.pdf)
- [qualified_long_horizon_control_flow.pdf](qualified_long_horizon_control_flow.pdf)
- [run_full_order_grid_control_flow.pdf](run_full_order_grid_control_flow.pdf)
- [run_recovery_boundary_map_control_flow.pdf](run_recovery_boundary_map_control_flow.pdf)
- [run_ablation_study_control_flow.pdf](run_ablation_study_control_flow.pdf)
- [optimize_lateralization_params_control_flow.pdf](optimize_lateralization_params_control_flow.pdf)
- [lateralization_alpha_env_control_flow.pdf](lateralization_alpha_env_control_flow.pdf)

注意: `lambda_z_bias` と `f_y_bias` は PyBullet の simulation-only link force であり、実機 WBC/GRF 制御ではありません。
注意: reduced-order/proxy の結果は探索・傾向確認用であり、full-order PyBullet 結果と混ぜて平均しないでください。
