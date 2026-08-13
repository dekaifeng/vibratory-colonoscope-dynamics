import numpy as np

from vibro_colonoscope import Actuation, SimulationConfig, simulate
from vibro_colonoscope.metrics import summarize
from vibro_colonoscope.model import Device, Friction


def test_zero_actuation_remains_at_rest() -> None:
    result = simulate(actuation=Actuation(force_amplitude_n=0.0), config=SimulationConfig(0.2, 500, 0))
    assert np.max(np.abs(result.body_position_m)) == 0.0
    assert np.max(np.abs(result.relative_position_m)) == 0.0


def test_nominal_solution_is_finite_and_forward() -> None:
    config = SimulationConfig(1.5, 600, 0.5)
    result = simulate(config=config)
    metrics = summarize(result, Device(), Friction(), Actuation(), config)
    assert np.all(np.isfinite(result.body_position_m))
    assert float(metrics["average_speed_mmps"]) > 0.0
    assert float(metrics["peak_stroke_mm"]) < 4.0
