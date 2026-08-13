import csv

import numpy as np

from vibro_colonoscope.control import LoadAwareExcitation
from vibro_colonoscope.geometry_experiments import run, sample_geometry_scenario
from vibro_colonoscope.model import SimulationConfig


def test_geometry_scenarios_are_reproducible() -> None:
    first = sample_geometry_scenario(np.random.default_rng(12))
    second = sample_geometry_scenario(np.random.default_rng(12))
    assert first == second


def test_geometry_study_separates_train_and_validation(tmp_path) -> None:
    policies = [
        LoadAwareExcitation(boost_amplitude_n=0.44),
        LoadAwareExcitation(boost_amplitude_n=0.46),
    ]
    run(
        tmp_path,
        training_trials=1,
        validation_trials=1,
        training_seed=1,
        validation_seed=2,
        config=SimulationConfig(0.2, 200, 0.0),
        policies=policies,
    )
    expected = (
        "training_candidates.csv",
        "validation_trials.csv",
        "validation_summary.csv",
        "selected_controller.csv",
        "figures/centerline_traversal.png",
        "figures/validation_comparison.png",
    )
    assert all((tmp_path / name).stat().st_size > 0 for name in expected)
    with (tmp_path / "validation_trials.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert {row["strategy"] for row in rows} == {"fixed", "optimized_load_aware"}
