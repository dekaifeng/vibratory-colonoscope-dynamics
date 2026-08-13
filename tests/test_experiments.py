import csv

import numpy as np

from vibro_colonoscope.experiments import run
from vibro_colonoscope.model import SimulationConfig


def test_experiment_writes_complete_artifacts(tmp_path) -> None:
    run(
        tmp_path,
        config=SimulationConfig(0.25, 300, 0.05),
        frequencies=np.array([20.0, 30.0]),
        amplitudes=np.array([0.2, 0.3]),
    )
    expected = (
        "nominal_metrics.csv",
        "design_space.csv",
        "friction_robustness.csv",
        "figures/nominal_response.png",
        "figures/design_space.png",
    )
    assert all((tmp_path / name).stat().st_size > 0 for name in expected)
    with (tmp_path / "design_space.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 4
    assert any(row["stroke_limit_exceeded"] == "False" for row in rows)
