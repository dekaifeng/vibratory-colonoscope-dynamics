"""Recheck the retained worst-stroke validation scenario at tighter resolution."""

import argparse
import csv
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .control import LoadAwareExcitation
from .course_experiments import course_metrics
from .geometry_experiments import sample_geometry_scenario
from .model import Device, SimulationConfig
from .simulation import simulate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, default=Path("results/geometry"))
    parser.add_argument("--output", type=Path, default=Path("tmp/numerical-check"))
    args = parser.parse_args()
    with (args.evidence / "selected_controller.csv").open() as stream:
        selected = next(csv.DictReader(stream))
    with (args.evidence / "validation_trials.csv").open() as stream:
        candidates = [r for r in csv.DictReader(stream) if r["strategy"] == "optimized_load_aware"]
    worst = max(candidates, key=lambda row: float(row["peak_stroke_mm"]))
    index = int(worst["trial"])
    rng = np.random.default_rng(int(selected["validation_seed"]))
    for _ in range(index + 1):
        course, friction, scenario = sample_geometry_scenario(rng)
    policy = LoadAwareExcitation(**{
        key: float(selected[key]) for key in (
            "base_amplitude_n", "boost_amplitude_n", "frequency_hz", "load_onset_n", "full_boost_load_n"
        )
    })
    args.output.mkdir(parents=True, exist_ok=False)
    rows = []
    for name, sampling, rtol, atol, step in (
        ("reference", 600, 2e-7, 1e-9, 1 / 1800),
        ("tight_integration", 600, 2e-8, 1e-10, 1 / 3600),
        ("dense_output", 2400, 2e-8, 1e-10, 1 / 3600),
    ):
        config = SimulationConfig(7.0, sampling, 0.0)
        result = simulate(friction=friction, config=config, course=course, policy=policy,
                          rtol=rtol, atol=atol, max_step_s=step)
        metrics = course_metrics(result, Device(), course, policy)
        rows.append({"setting": name, "sample_rate_hz": sampling, "rtol": rtol,
                     "atol": atol, "max_step_s": step, **metrics,
                     "stroke_margin_mm": 4.0 - float(metrics["peak_stroke_mm"])})
    report = {
        "trial": index, "validation_seed": int(selected["validation_seed"]),
        "policy": asdict(policy), "scenario": scenario, "settings": rows,
        "boundary": "single retained worst-stroke case; no hardware or global convergence claim",
    }
    # Crossing time can be absent for a failed traversal; JSON uses null rather than NaN.
    for row in rows:
        for key, value in row.items():
            if isinstance(value, float) and not np.isfinite(value):
                row[key] = None
    (args.output / "summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
