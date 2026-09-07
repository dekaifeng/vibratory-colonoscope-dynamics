import numpy as np
import pytest

from vibro_colonoscope import geometry_experiments as study
from vibro_colonoscope.model import SimulationConfig
from vibro_colonoscope.simulation import simulate


def test_rejects_all_infeasible_candidates_instead_of_selecting_one(monkeypatch):
    monkeypatch.setattr(study, "simulate", lambda **kwargs: None)
    monkeypatch.setattr(study, "course_metrics", lambda *args: {
        "stroke_limit_exceeded": True, "peak_stroke_mm": 4.1,
    })
    scenarios = [study.sample_geometry_scenario(np.random.default_rng(1))]
    with pytest.raises(RuntimeError, match="no feasible"):
        study.tune_policy(scenarios, SimulationConfig())


def test_margin_can_reject_a_nominally_below_limit_candidate():
    row = {"stroke_limit_exceeded": False, "peak_stroke_mm": 3.95,
           "passed": True, "final_progress_mm": 155, "input_energy_mj": 250}
    assert study._score([row])[0] == 1
    assert study._score([row], 0.2)[0] == -1


def test_wilson_interval_preserves_small_sample_uncertainty():
    low, high = study.wilson_interval(4, 16)
    assert 0.10 < low < 0.11
    assert 0.49 < high < 0.50
    assert study.wilson_interval(0, 16)[1] > 0


@pytest.mark.parametrize("options", [{"rtol": float("nan")}, {"atol": 0}, {"max_step_s": -1}])
def test_invalid_integrator_settings_are_rejected(options):
    with pytest.raises(ValueError):
        simulate(**options)
