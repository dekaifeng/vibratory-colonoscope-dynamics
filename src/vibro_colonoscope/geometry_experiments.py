"""Tune on training centerlines and evaluate once on frozen validation courses."""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .control import FixedExcitation, LoadAwareExcitation
from .course_experiments import course_metrics
from .environment import Fold
from .geometry import Centerline, CenterlineCourse
from .model import Device, Friction, SimulationConfig
from .simulation import SimulationResult, simulate


def _write_rows(path: Path, rows: list[dict[str, object]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _scaled_friction(base: Friction, scale: float) -> Friction:
    return replace(
        base,
        forward_static_n=base.forward_static_n * scale,
        forward_coulomb_n=base.forward_coulomb_n * scale,
        backward_static_n=base.backward_static_n * scale,
        backward_coulomb_n=base.backward_coulomb_n * scale,
    )


def sample_geometry_scenario(
    rng: np.random.Generator,
) -> tuple[CenterlineCourse, Friction, dict[str, float]]:
    base = CenterlineCourse()
    primary_scale = float(rng.uniform(0.75, 1.30))
    secondary_scale = float(rng.uniform(0.70, 1.35))
    wavelength_scale = float(rng.uniform(0.90, 1.10))
    bends = (
        replace(
            base.centerline.bends[0],
            heading_amplitude_rad=(
                base.centerline.bends[0].heading_amplitude_rad * primary_scale
            ),
            wavelength_m=base.centerline.bends[0].wavelength_m * wavelength_scale,
        ),
        replace(
            base.centerline.bends[1],
            heading_amplitude_rad=(
                base.centerline.bends[1].heading_amplitude_rad * secondary_scale
            ),
            phase_rad=base.centerline.bends[1].phase_rad + float(rng.uniform(-0.35, 0.35)),
        ),
    )
    fold_scales = rng.uniform(0.70, 1.35, len(base.folds))
    folds = tuple(
        Fold(
            fold.center_m + float(rng.uniform(-0.003, 0.003)),
            fold.width_m * float(rng.uniform(0.85, 1.15)),
            fold.peak_drag_n * float(scale),
        )
        for fold, scale in zip(base.folds, fold_scales)
    )
    curvature_scale = float(rng.uniform(0.75, 1.30))
    friction_scale = float(rng.uniform(0.80, 1.25))
    course = replace(
        base,
        centerline=Centerline(bends),
        curvature_drag_gain_nm=base.curvature_drag_gain_nm * curvature_scale,
        folds=folds,
    )
    scenario = {
        "friction_scale": friction_scale,
        "primary_bend_scale": primary_scale,
        "secondary_bend_scale": secondary_scale,
        "wavelength_scale": wavelength_scale,
        "curvature_drag_scale": curvature_scale,
        "mean_fold_scale": float(np.mean(fold_scales)),
    }
    return course, _scaled_friction(Friction(), friction_scale), scenario


def candidate_policies() -> list[LoadAwareExcitation]:
    return [
        LoadAwareExcitation(
            boost_amplitude_n=boost,
            load_onset_n=onset,
            full_boost_load_n=onset + 0.045,
        )
        for boost in (0.44, 0.46, 0.48)
        for onset in (0.025, 0.040)
    ]


def _score(
    rows: list[dict[str, object]], minimum_stroke_margin_mm: float = 0.0
) -> tuple[float, float, float]:
    feasible = [row for row in rows if (
        not bool(row["stroke_limit_exceeded"])
        and float(row["peak_stroke_mm"]) <= Device().stroke_limit_m * 1000 - minimum_stroke_margin_mm
    )]
    if len(feasible) != len(rows):
        return (-1.0, -1.0, -float("inf"))
    return (
        float(np.mean([bool(row["passed"]) for row in rows])),
        float(np.median([float(row["final_progress_mm"]) for row in rows])),
        -float(np.median([float(row["input_energy_mj"]) for row in rows])),
    )


def tune_policy(
    scenarios: list[tuple[CenterlineCourse, Friction, dict[str, float]]],
    config: SimulationConfig,
    policies: list[LoadAwareExcitation] | None = None,
    minimum_stroke_margin_mm: float = 0.0,
) -> tuple[LoadAwareExcitation, list[dict[str, object]]]:
    device = Device()
    if (not scenarios or not math.isfinite(minimum_stroke_margin_mm)
            or not 0 <= minimum_stroke_margin_mm < device.stroke_limit_m * 1000):
        raise ValueError("require scenarios and a finite margin smaller than the stroke limit")
    candidates = candidate_policies() if policies is None else policies
    candidate_rows: list[dict[str, object]] = []
    best_policy: LoadAwareExcitation | None = None
    best_score = (-float("inf"), -float("inf"), -float("inf"))
    for candidate_id, policy in enumerate(candidates):
        trial_rows = []
        for course, friction, _scenario in scenarios:
            result = simulate(
                device=device, friction=friction, config=config, course=course, policy=policy
            )
            trial_rows.append(course_metrics(result, device, course, policy))
        score = _score(trial_rows, minimum_stroke_margin_mm)
        candidate_rows.append(
            {
                "candidate_id": candidate_id,
                "boost_amplitude_n": policy.boost_amplitude_n,
                "load_onset_n": policy.load_onset_n,
                "full_boost_load_n": policy.full_boost_load_n,
                "training_pass_rate_pct": 100.0 * score[0],
                "training_median_progress_mm": score[1],
                "training_median_energy_mj": -score[2],
                "stroke_feasible": score[0] >= 0.0,
                "minimum_required_margin_mm": minimum_stroke_margin_mm,
                "worst_training_margin_mm": device.stroke_limit_m * 1000 - max(
                    float(row["peak_stroke_mm"]) for row in trial_rows
                ),
            }
        )
        if score[0] >= 0 and score > best_score:
            best_score = score
            best_policy = policy
    if best_policy is None:
        raise RuntimeError("no feasible controller candidate")
    return best_policy, candidate_rows


def evaluate_policies(
    scenarios: list[tuple[CenterlineCourse, Friction, dict[str, float]]],
    config: SimulationConfig,
    selected: LoadAwareExcitation,
) -> list[dict[str, object]]:
    device = Device()
    policies = {"fixed": FixedExcitation(), "optimized_load_aware": selected}
    rows: list[dict[str, object]] = []
    for trial, (course, friction, scenario) in enumerate(scenarios):
        for label, policy in policies.items():
            result = simulate(
                device=device, friction=friction, config=config, course=course, policy=policy
            )
            rows.append(
                {
                    "trial": trial,
                    "strategy": label,
                    **scenario,
                    **course_metrics(result, device, course, policy),
                }
            )
    return rows


def wilson_interval(passes: int, trials: int) -> tuple[float, float]:
    if trials <= 0 or not 0 <= passes <= trials:
        raise ValueError("require 0 <= passes <= positive trials")
    z = 1.959963984540054
    rate = passes / trials
    denominator = 1 + z * z / trials
    center = (rate + z * z / (2 * trials)) / denominator
    radius = z * math.sqrt(rate * (1 - rate) / trials + z * z / (4 * trials**2)) / denominator
    return max(0.0, center - radius), min(1.0, center + radius)


def _summary(
    rows: list[dict[str, object]], required_margin_mm: float = 0.0
) -> list[dict[str, object]]:
    output = []
    for label in ("fixed", "optimized_load_aware"):
        selected = [row for row in rows if row["strategy"] == label]
        crossings = [float(row["crossing_time_s"]) for row in selected if bool(row["passed"])]
        low, high = wilson_interval(sum(bool(row["passed"]) for row in selected), len(selected))
        output.append(
            {
                "strategy": label,
                "trials": len(selected),
                "required_margin_mm": required_margin_mm,
                "margin_violations": sum(
                    float(row["peak_stroke_mm"]) > Device().stroke_limit_m * 1000 - required_margin_mm
                    for row in selected
                ),
                "pass_rate_95ci_low_pct": 100 * low,
                "pass_rate_95ci_high_pct": 100 * high,
                "minimum_stroke_margin_mm": Device().stroke_limit_m * 1000 - max(
                    float(row["peak_stroke_mm"]) for row in selected
                ),
                "passes": sum(bool(row["passed"]) for row in selected),
                "pass_rate_pct": 100.0 * np.mean([bool(row["passed"]) for row in selected]),
                "median_crossing_time_s": float(np.median(crossings)) if crossings else float("nan"),
                "median_final_progress_mm": float(
                    np.median([float(row["final_progress_mm"]) for row in selected])
                ),
                "median_input_energy_mj": float(
                    np.median([float(row["input_energy_mj"]) for row in selected])
                ),
                "worst_peak_stroke_mm": max(float(row["peak_stroke_mm"]) for row in selected),
            }
        )
    return output


def _plot_geometry(
    course: CenterlineCourse,
    results: dict[str, SimulationResult],
    output: Path,
) -> None:
    progress = np.linspace(0.0, course.target_m, 700)
    x, y = course.centerline.coordinates(progress)
    loads = np.array([course.load_magnitude(value) for value in progress])
    figure, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    scatter = axes[0].scatter(x * 1000.0, y * 1000.0, c=loads, s=8, cmap="viridis")
    figure.colorbar(scatter, ax=axes[0], label="local additional load (N)")
    axes[0].set(xlabel="x (mm)", ylabel="y (mm)", title="Planar centerline and load")
    axes[0].axis("equal")
    axes[0].grid(alpha=0.25)
    colors = {"fixed": "tab:blue", "optimized_load_aware": "tab:orange"}
    for label, result in results.items():
        reached = min(float(np.max(result.body_position_m)), course.target_m)
        mask = progress <= reached
        axes[1].plot(
            x[mask] * 1000.0,
            y[mask] * 1000.0,
            color=colors[label],
            linewidth=3,
            label=label.replace("_", " "),
        )
        axes[1].scatter(x[mask][-1] * 1000.0, y[mask][-1] * 1000.0, color=colors[label], s=55)
    axes[1].plot(x * 1000.0, y * 1000.0, color="0.8", linewidth=7, zorder=-1)
    axes[1].set(xlabel="x (mm)", ylabel="y (mm)", title="Representative 7 s traversal")
    axes[1].axis("equal")
    axes[1].grid(alpha=0.25)
    axes[1].legend()
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def _plot_validation(rows: list[dict[str, object]], output: Path) -> None:
    labels = ("fixed", "optimized_load_aware")
    display = ("fixed", "optimized")
    pass_rates = [
        100.0 * np.mean([bool(row["passed"]) for row in rows if row["strategy"] == label])
        for label in labels
    ]
    energies = [
        [float(row["input_energy_mj"]) for row in rows if row["strategy"] == label]
        for label in labels
    ]
    figure, axes = plt.subplots(1, 2, figsize=(9, 4))
    axes[0].bar(display, pass_rates, color=["tab:blue", "tab:orange"])
    axes[0].set(ylabel="pass rate (%)", ylim=(0, 105), title="Frozen validation set")
    axes[1].boxplot(energies, tick_labels=display, patch_artist=True)
    axes[1].set(ylabel="input energy (mJ)", title="Control-effort trade-off")
    for axis in axes:
        axis.grid(axis="y", alpha=0.3)
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def run(
    output_dir: Path,
    *,
    training_trials: int = 6,
    validation_trials: int = 16,
    training_seed: int = 20260814,
    validation_seed: int = 20260914,
    config: SimulationConfig | None = None,
    policies: list[LoadAwareExcitation] | None = None,
    minimum_stroke_margin_mm: float = 0.0,
) -> None:
    if training_trials <= 0 or validation_trials <= 0 or training_seed == validation_seed:
        raise ValueError("trial counts must be positive and train/validation seeds must differ")
    config = SimulationConfig(7.0, 600.0, 0.0) if config is None else config
    output_dir.mkdir(parents=True, exist_ok=True)
    figure_dir = output_dir / "figures"
    figure_dir.mkdir(exist_ok=True)
    train_rng = np.random.default_rng(training_seed)
    validation_rng = np.random.default_rng(validation_seed)
    training = [sample_geometry_scenario(train_rng) for _ in range(training_trials)]
    validation = [sample_geometry_scenario(validation_rng) for _ in range(validation_trials)]
    selected, candidate_rows = tune_policy(training, config, policies, minimum_stroke_margin_mm)
    validation_rows = evaluate_policies(validation, config, selected)
    _write_rows(output_dir / "training_candidates.csv", candidate_rows)
    _write_rows(output_dir / "validation_trials.csv", validation_rows)
    _write_rows(
        output_dir / "validation_summary.csv", _summary(validation_rows, minimum_stroke_margin_mm)
    )
    _write_rows(
        output_dir / "selected_controller.csv",
        [
            {
                "base_amplitude_n": selected.base_amplitude_n,
                "boost_amplitude_n": selected.boost_amplitude_n,
                "frequency_hz": selected.frequency_hz,
                "load_onset_n": selected.load_onset_n,
                "full_boost_load_n": selected.full_boost_load_n,
                "training_seed": training_seed,
                "validation_seed": validation_seed,
                "minimum_training_stroke_margin_mm": minimum_stroke_margin_mm,
            }
        ],
    )
    representative_course, representative_friction, _ = validation[0]
    representative_results = {
        "fixed": simulate(
            friction=representative_friction,
            config=config,
            course=representative_course,
            policy=FixedExcitation(),
        ),
        "optimized_load_aware": simulate(
            friction=representative_friction,
            config=config,
            course=representative_course,
            policy=selected,
        ),
    }
    _plot_geometry(
        representative_course, representative_results, figure_dir / "centerline_traversal.png"
    )
    _plot_validation(validation_rows, figure_dir / "validation_comparison.png")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("results/geometry"))
    parser.add_argument("--training-trials", type=int, default=6)
    parser.add_argument("--validation-trials", type=int, default=16)
    parser.add_argument("--training-seed", type=int, default=20260814)
    parser.add_argument("--validation-seed", type=int, default=20260914)
    parser.add_argument("--minimum-stroke-margin-mm", type=float, default=0.0)
    arguments = parser.parse_args()
    run(
        arguments.output_dir,
        training_trials=arguments.training_trials,
        validation_trials=arguments.validation_trials,
        training_seed=arguments.training_seed,
        validation_seed=arguments.validation_seed,
        minimum_stroke_margin_mm=arguments.minimum_stroke_margin_mm,
    )


if __name__ == "__main__":
    main()
