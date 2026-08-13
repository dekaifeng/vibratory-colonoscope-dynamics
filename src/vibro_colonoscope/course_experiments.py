"""Evaluate fixed and load-aware excitation on synthetic folded courses."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import trapezoid

from .control import ExcitationPolicy, FixedExcitation, LoadAwareExcitation
from .environment import Course, Fold
from .model import Device, Friction, SimulationConfig
from .simulation import SimulationResult, simulate


def course_metrics(
    result: SimulationResult,
    device: Device,
    course: Course,
    policy: ExcitationPolicy,
) -> dict[str, float | bool]:
    crossed = np.flatnonzero(result.body_position_m >= course.target_m)
    crossing_time = float(result.time_s[crossed[0]]) if crossed.size else float("nan")
    running_peak = np.maximum.accumulate(result.body_position_m)
    backward_slip = float(np.max(running_peak - result.body_position_m))
    oscillator_velocity = result.body_velocity_mps + result.relative_velocity_mps
    energy_j = float(trapezoid(np.abs(result.actuator_force_n * oscillator_velocity), result.time_s))
    peak_stroke_m = float(np.max(np.abs(result.relative_position_m)))
    passed = bool(crossed.size and peak_stroke_m <= device.stroke_limit_m)
    base_amplitude = float(np.min(result.commanded_amplitude_n))
    boosted = result.commanded_amplitude_n > base_amplitude + 1e-6
    return {
        "passed": passed,
        "crossing_time_s": crossing_time,
        "final_progress_mm": float(result.body_position_m[-1] * 1000.0),
        "maximum_backward_slip_mm": backward_slip * 1000.0,
        "peak_stroke_mm": peak_stroke_m * 1000.0,
        "input_energy_mj": energy_j * 1000.0,
        "mean_command_amplitude_n": float(np.mean(result.commanded_amplitude_n)),
        "boost_duty_pct": float(100.0 * np.mean(boosted)),
        "stroke_limit_exceeded": peak_stroke_m > device.stroke_limit_m,
        "frequency_hz": policy.frequency_hz,
    }


def _scaled_friction(base: Friction, scale: float) -> Friction:
    return replace(
        base,
        forward_static_n=base.forward_static_n * scale,
        forward_coulomb_n=base.forward_coulomb_n * scale,
        backward_static_n=base.backward_static_n * scale,
        backward_coulomb_n=base.backward_coulomb_n * scale,
    )


def sample_scenario(rng: np.random.Generator) -> tuple[Course, Friction, dict[str, float]]:
    base_course = Course()
    friction_scale = float(rng.uniform(0.80, 1.25))
    curvature_scale = float(rng.uniform(0.75, 1.35))
    fold_scales = rng.uniform(0.70, 1.40, len(base_course.folds))
    folds = tuple(
        Fold(
            center_m=fold.center_m + float(rng.uniform(-0.003, 0.003)),
            width_m=fold.width_m * float(rng.uniform(0.85, 1.15)),
            peak_drag_n=fold.peak_drag_n * float(scale),
        )
        for fold, scale in zip(base_course.folds, fold_scales)
    )
    course = replace(
        base_course,
        curvature_drag_n=base_course.curvature_drag_n * curvature_scale,
        folds=folds,
    )
    return (
        course,
        _scaled_friction(Friction(), friction_scale),
        {
            "friction_scale": friction_scale,
            "curvature_scale": curvature_scale,
            "mean_fold_scale": float(np.mean(fold_scales)),
        },
    )


def _write_rows(path: Path, rows: list[dict[str, object]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _trajectory_rows(
    results: dict[str, SimulationResult], course: Course
) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    for label, result in results.items():
        for index in range(0, result.time_s.size, 5):
            position = result.body_position_m[index]
            rows.append(
                {
                    "strategy": label,
                    "time_s": float(result.time_s[index]),
                    "position_mm": float(position * 1000.0),
                    "velocity_mmps": float(result.body_velocity_mps[index] * 1000.0),
                    "stroke_mm": float(result.relative_position_m[index] * 1000.0),
                    "command_amplitude_n": float(result.commanded_amplitude_n[index]),
                    "local_load_n": course.load_magnitude(float(position)),
                }
            )
    return rows


def _plot_trajectories(
    results: dict[str, SimulationResult], course: Course, output: Path
) -> None:
    figure, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    colors = {"fixed": "tab:blue", "load_aware": "tab:orange"}
    for label, result in results.items():
        display = label.replace("_", " ")
        color = colors[label]
        axes[0].plot(result.time_s, result.body_position_m * 1000.0, label=display, color=color)
        axes[1].plot(result.time_s, result.commanded_amplitude_n, label=display, color=color)
        axes[2].plot(result.time_s, result.relative_position_m * 1000.0, label=display, color=color)
    axes[0].axhline(course.target_m * 1000.0, color="black", linestyle="--", label="target")
    axes[0].set_ylabel("progress (mm)")
    axes[1].set_ylabel("command (N)")
    axes[2].axhline(4.0, color="tab:red", linestyle="--", linewidth=1)
    axes[2].axhline(-4.0, color="tab:red", linestyle="--", linewidth=1)
    axes[2].set(ylabel="stroke (mm)", xlabel="time (s)")
    axes[0].legend(loc="upper left")
    for axis in axes:
        axis.grid(alpha=0.3)
    figure.suptitle("Representative folded-course traversal")
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def _plot_summary(rows: list[dict[str, object]], output: Path) -> None:
    labels = ["fixed", "load_aware"]
    pass_rates = [
        100.0 * np.mean([bool(row["passed"]) for row in rows if row["strategy"] == label])
        for label in labels
    ]
    progress = [
        [float(row["final_progress_mm"]) for row in rows if row["strategy"] == label]
        for label in labels
    ]
    figure, axes = plt.subplots(1, 2, figsize=(9, 4))
    axes[0].bar(["fixed", "load-aware"], pass_rates, color=["tab:blue", "tab:orange"])
    axes[0].set(ylabel="pass rate (%)", ylim=(0, 105), title="Target completion")
    axes[1].boxplot(progress, tick_labels=["fixed", "load-aware"], patch_artist=True)
    axes[1].set(ylabel="final progress (mm)", title="Deterministic scenario set")
    for axis in axes:
        axis.grid(axis="y", alpha=0.3)
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def _summary_rows(rows: list[dict[str, object]]) -> list[dict[str, object]]:
    summary: list[dict[str, object]] = []
    for label in ("fixed", "load_aware"):
        selected = [row for row in rows if row["strategy"] == label]
        crossing = [float(row["crossing_time_s"]) for row in selected if bool(row["passed"])]
        summary.append(
            {
                "strategy": label,
                "trials": len(selected),
                "passes": sum(bool(row["passed"]) for row in selected),
                "pass_rate_pct": 100.0 * np.mean([bool(row["passed"]) for row in selected]),
                "median_crossing_time_s": float(np.median(crossing)) if crossing else float("nan"),
                "median_final_progress_mm": float(
                    np.median([float(row["final_progress_mm"]) for row in selected])
                ),
                "median_input_energy_mj": float(
                    np.median([float(row["input_energy_mj"]) for row in selected])
                ),
                "worst_peak_stroke_mm": max(float(row["peak_stroke_mm"]) for row in selected),
            }
        )
    return summary


def run(
    output_dir: Path,
    *,
    trials: int = 24,
    seed: int = 20260813,
    config: SimulationConfig | None = None,
) -> None:
    if trials <= 0:
        raise ValueError("trials must be positive")
    output_dir.mkdir(parents=True, exist_ok=True)
    figure_dir = output_dir / "figures"
    figure_dir.mkdir(exist_ok=True)
    device = Device()
    config = (
        SimulationConfig(duration_s=7.0, sample_rate_hz=600.0, discard_s=0.0)
        if config is None
        else config
    )
    policies: dict[str, ExcitationPolicy] = {
        "fixed": FixedExcitation(),
        "load_aware": LoadAwareExcitation(),
    }

    representative_course = Course()
    representative = {
        label: simulate(
            device=device,
            friction=Friction(),
            config=config,
            course=representative_course,
            policy=policy,
        )
        for label, policy in policies.items()
    }
    _write_rows(
        output_dir / "representative_trajectories.csv",
        _trajectory_rows(representative, representative_course),
    )
    _plot_trajectories(
        representative, representative_course, figure_dir / "course_trajectories.png"
    )

    rng = np.random.default_rng(seed)
    rows: list[dict[str, object]] = []
    for trial in range(trials):
        course, friction, scenario = sample_scenario(rng)
        for label, policy in policies.items():
            result = simulate(
                device=device,
                friction=friction,
                config=config,
                course=course,
                policy=policy,
            )
            rows.append(
                {
                    "trial": trial,
                    "strategy": label,
                    **scenario,
                    **course_metrics(result, device, course, policy),
                }
            )
    _write_rows(output_dir / "monte_carlo_trials.csv", rows)
    _write_rows(output_dir / "summary_metrics.csv", _summary_rows(rows))
    _plot_summary(rows, figure_dir / "strategy_comparison.png")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("results/course"))
    parser.add_argument("--trials", type=int, default=24)
    parser.add_argument("--seed", type=int, default=20260813)
    arguments = parser.parse_args()
    run(arguments.output_dir, trials=arguments.trials, seed=arguments.seed)


if __name__ == "__main__":
    main()
