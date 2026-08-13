import csv

import numpy as np

from vibro_colonoscope import (
    Course,
    FixedExcitation,
    LoadAwareExcitation,
    SimulationConfig,
    simulate,
)
from vibro_colonoscope.course_experiments import course_metrics, run, sample_scenario
from vibro_colonoscope.model import Device


def test_course_load_increases_at_fold() -> None:
    course = Course()
    assert course.load_magnitude(course.folds[0].center_m) > course.load_magnitude(0.0)
    assert course.resistance_force(0.05, 0.01) > 0.0
    assert course.resistance_force(0.05, -0.01) < 0.0


def test_load_aware_policy_is_bounded_and_monotonic() -> None:
    policy = LoadAwareExcitation()
    amplitudes = [policy.amplitude(load, 0.0) for load in (0.0, 0.03, 0.055, 0.08, 0.2)]
    assert amplitudes == sorted(amplitudes)
    assert amplitudes[0] == policy.base_amplitude_n
    assert amplitudes[-1] == policy.boost_amplitude_n


def test_course_simulation_is_finite_and_reports_metrics() -> None:
    config = SimulationConfig(0.5, 300, 0.0)
    course = Course(target_m=0.01)
    policy = FixedExcitation()
    result = simulate(config=config, course=course, policy=policy)
    metrics = course_metrics(result, Device(), course, policy)
    assert np.all(np.isfinite(result.environment_force_n))
    assert result.commanded_amplitude_n.shape == result.time_s.shape
    assert float(metrics["peak_stroke_mm"]) > 0.0


def test_scenarios_are_reproducible() -> None:
    first = sample_scenario(np.random.default_rng(42))
    second = sample_scenario(np.random.default_rng(42))
    assert first == second


def test_course_study_writes_paired_artifacts(tmp_path) -> None:
    run(tmp_path, trials=1, seed=7, config=SimulationConfig(0.2, 200, 0.0))
    expected = (
        "representative_trajectories.csv",
        "monte_carlo_trials.csv",
        "summary_metrics.csv",
        "figures/course_trajectories.png",
        "figures/strategy_comparison.png",
    )
    assert all((tmp_path / name).stat().st_size > 0 for name in expected)
    with (tmp_path / "monte_carlo_trials.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert {row["strategy"] for row in rows} == {"fixed", "load_aware"}
    assert {row["trial"] for row in rows} == {"0"}
