from __future__ import annotations

from a1_experiments.qualified_long_horizon import LongHorizonSpec, QualifiedLongHorizonSimulator


def make_sim() -> QualifiedLongHorizonSimulator:
    controller_params = {
        "nominal_trot_frequency": 2.0,
        "max_lateral_foot_offset": 0.045,
        "max_touchdown_advance": 0.04,
        "max_grf_bias": 0.18,
    }
    boundary_params = {
        "jmax_default": 5.0,
        "eps_model_default": 0.7,
        "delta_on": 0.6,
        "delta_off": 0.84,
        "alpha_smoothing": 0.15,
    }
    return QualifiedLongHorizonSimulator(controller_params, boundary_params, LongHorizonSpec())


def test_baseline_is_one_kilometer_qualified() -> None:
    row = make_sim().simulate_baseline("symmetric", speed=1.0, friction=0.8, seed=1, trial_id="baseline")
    assert row["target_distance_m"] == 1000.0
    assert row["baseline_qualified"] is True
    assert row["final_x"] > 990.0
    assert row["contact_switches"] > 3000


def test_disturbance_trial_has_nontrivial_distance_gate() -> None:
    row = make_sim().simulate_disturbance("conditional", 1.0, 0.8, 0.75, 2.0, 2, "none", "dist")
    assert row["distance_qualified"] is True
    assert row["pre_push_distance_m"] >= 5.0
    assert row["post_push_distance_m"] >= 15.0
    assert row["total_distance_m"] >= 20.0
    assert row["contact_switches"] >= 80
