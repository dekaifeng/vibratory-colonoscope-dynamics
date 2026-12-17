"""Stick-slip regime map and online adaptive frequency-tracking benchmark."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, replace
from math import tanh
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import trapezoid

from .control import AdaptiveExcitation, ExcitationPolicy, FixedExcitation, LoadAwareExcitation
from .environment import Course, Fold
from .metrics import summarize
from .model import Actuation, Device, Friction, SimulationConfig
from .simulation import SimulationResult, simulate

REGIME_ORDER = (
    "backward_slip",
    "stalled",
    "periodic_forward",
    "high_speed_stick_slip",
)


def classify_regime(
    average_speed_mmps: float,
    stroke_limit_exceeded: bool,
    *,
    stall_threshold_mmps: float = 1.0,
) -> str:
    """Classify steady-state stick-slip locomotion regime."""
    if average_speed_mmps < -stall_threshold_mmps:
        return "backward_slip"
    if abs(average_speed_mmps) <= stall_threshold_mmps:
        return "stalled"
    if stroke_limit_exceeded:
        return "high_speed_stick_slip"
    return "periodic_forward"


def friction_with_asymmetry(base: Friction, asymmetry_ratio: float) -> Friction:
    """Return a Friction profile whose backward/forward ratio equals asymmetry_ratio."""
    return replace(
        base,
        backward_static_n=base.forward_static_n * asymmetry_ratio,
        backward_coulomb_n=base.forward_coulomb_n * asymmetry_ratio,
    )


def sweep_regime_map(
    *,
    frequencies_hz: np.ndarray | None = None,
    asymmetry_ratios: np.ndarray | None = None,
    force_amplitude_n: float = 0.25,
    device: Device | None = None,
    base_friction: Friction | None = None,
    config: SimulationConfig | None = None,
) -> list[dict[str, float | bool | str]]:
    """Sweep excitation frequency vs. friction asymmetry ratio and classify regimes."""
    device = Device() if device is None else device
    base_friction = Friction() if base_friction is None else base_friction
    config = (
        SimulationConfig(duration_s=2.0, sample_rate_hz=800.0, discard_s=0.6)
        if config is None
        else config
    )
    frequencies = (
        np.linspace(10.0, 46.0, 19) if frequencies_hz is None else np.asarray(frequencies_hz)
    )
    ratios = (
        np.linspace(0.6, 2.0, 15) if asymmetry_ratios is None else np.asarray(asymmetry_ratios)
    )

    rows: list[dict[str, float | bool | str]] = []
    for ratio in ratios:
        friction = friction_with_asymmetry(base_friction, float(ratio))
        for freq in frequencies:
            actuation = Actuation(force_amplitude_n=force_amplitude_n, frequency_hz=float(freq))
            result = simulate(device, friction, actuation, config)
            summary = summarize(result, device, friction, actuation, config)
            mask = result.time_s >= config.discard_s
            wall_force = np.abs(result.friction_force_n[mask] + result.environment_force_n[mask])
            peak_wall_force_n = float(np.max(wall_force))
            avg_speed = float(summary["average_speed_mmps"])
            peak_stroke_mm = float(summary["peak_stroke_mm"])
            stroke_exceeded = bool(summary["stroke_limit_exceeded"])
            cycle_disp_mm = avg_speed / float(freq)
            stroke_efficiency = cycle_disp_mm / peak_stroke_mm if peak_stroke_mm > 1e-9 else 0.0
            regime = classify_regime(avg_speed, stroke_exceeded)
            rows.append(
                {
                    "frequency_hz": float(freq),
                    "asymmetry_ratio": float(ratio),
                    "force_amplitude_n": float(force_amplitude_n),
                    "regime": regime,
                    "average_speed_mmps": avg_speed,
                    "net_progress_mm": float(summary["net_progress_mm"]),
                    "peak_stroke_mm": peak_stroke_mm,
                    "stroke_efficiency": stroke_efficiency,
                    "peak_wall_force_n": peak_wall_force_n,
                    "mean_input_power_mw": float(summary["mean_input_power_mw"]),
                    "stroke_limit_exceeded": stroke_exceeded,
                }
            )
    return rows


@dataclass(frozen=True)
class DriftingCourse:
    """Folded course whose surface friction shifts spatially along the lumen."""

    base_course: Course
    initial_friction_scale: float = 1.0
    mid_friction_scale: float = 1.9
    late_friction_scale: float = 0.75
    drift_start_m: float = 0.035
    drift_end_m: float = 0.105
    transition_width_m: float = 0.008

    @property
    def target_m(self) -> float:
        return self.base_course.target_m

    def friction_scale(self, position_m: float) -> float:
        enter = 0.5 * (1.0 + tanh((position_m - self.drift_start_m) / self.transition_width_m))
        exit_ = 0.5 * (1.0 + tanh((position_m - self.drift_end_m) / self.transition_width_m))
        return (
            self.initial_friction_scale
            + (self.mid_friction_scale - self.initial_friction_scale) * enter
            + (self.late_friction_scale - self.mid_friction_scale) * exit_
        )

    def local_friction(self, position_m: float, base: Friction) -> Friction:
        scale = self.friction_scale(position_m)
        return replace(
            base,
            forward_static_n=base.forward_static_n * scale,
            forward_coulomb_n=base.forward_coulomb_n * scale,
            backward_static_n=base.backward_static_n * scale,
            backward_coulomb_n=base.backward_coulomb_n * scale,
        )

    def load_magnitude(self, position_m: float) -> float:
        return self.base_course.load_magnitude(position_m)

    def resistance_force(self, position_m: float, velocity_mps: float) -> float:
        return self.base_course.resistance_force(position_m, velocity_mps)


def _evaluate_course_run(
    result: SimulationResult,
    device: Device,
    course: DriftingCourse,
    *,
    stall_speed_mmps: float = 5.0,
) -> dict[str, float | bool]:
    duration_s = float(result.time_s[-1] - result.time_s[0])
    final_progress_mm = float(result.body_position_m[-1] * 1000.0)
    net_speed_mmps = final_progress_mm / duration_s if duration_s > 0.0 else 0.0
    crossed = np.flatnonzero(result.body_position_m >= course.target_m)
    peak_stroke_mm = float(np.max(np.abs(result.relative_position_m)) * 1000.0)
    stroke_exceeded = peak_stroke_mm > device.stroke_limit_m * 1000.0
    passed = bool(crossed.size and not stroke_exceeded)

    # Measure fraction of 0.25 s windows where body progression stalled.
    step = max(1, round(0.25 * (result.time_s.size - 1) / duration_s))
    win_speeds = (
        (result.body_position_m[step::step] - result.body_position_m[:-step:step])
        / (result.time_s[step::step] - result.time_s[:-step:step])
        * 1000.0
    )
    stall_fraction_pct = float(100.0 * np.mean(win_speeds < stall_speed_mmps)) if win_speeds.size else 0.0

    osc_vel = result.body_velocity_mps + result.relative_velocity_mps
    energy_mj = float(
        trapezoid(np.abs(result.actuator_force_n * osc_vel), result.time_s) * 1000.0
    )
    peak_wall_force_n = float(np.max(np.abs(result.friction_force_n + result.environment_force_n)))
    mean_freq = (
        float(np.mean(result.commanded_frequency_hz))
        if result.commanded_frequency_hz is not None
        else float("nan")
    )
    return {
        "passed": passed,
        "final_progress_mm": final_progress_mm,
        "net_speed_mmps": net_speed_mmps,
        "stall_fraction_pct": stall_fraction_pct,
        "peak_stroke_mm": peak_stroke_mm,
        "stroke_limit_exceeded": stroke_exceeded,
        "input_energy_mj": energy_mj,
        "peak_wall_force_n": peak_wall_force_n,
        "mean_frequency_hz": mean_freq,
    }


def sample_drifting_course(rng: np.random.Generator) -> DriftingCourse:
    """Sample a folded course with mid-run friction drift and fold perturbations."""
    base = Course()
    fold_scales = rng.uniform(0.85, 1.35, len(base.folds))
    folds = tuple(
        Fold(
            center_m=fold.center_m + float(rng.uniform(-0.004, 0.004)),
            width_m=fold.width_m * float(rng.uniform(0.90, 1.15)),
            peak_drag_n=fold.peak_drag_n * float(scale),
        )
        for fold, scale in zip(base.folds, fold_scales)
    )
    course = replace(
        base,
        curvature_drag_n=base.curvature_drag_n * float(rng.uniform(0.85, 1.30)),
        folds=folds,
    )
    return DriftingCourse(
        base_course=course,
        initial_friction_scale=float(rng.uniform(0.90, 1.10)),
        mid_friction_scale=float(rng.uniform(1.60, 2.20)),
        late_friction_scale=float(rng.uniform(0.70, 0.90)),
        drift_start_m=float(rng.uniform(0.025, 0.045)),
        drift_end_m=float(rng.uniform(0.095, 0.115)),
    )


def run_adaptive_benchmark(
    *,
    trials: int = 12,
    seed: int = 20261216,
    config: SimulationConfig | None = None,
) -> tuple[
    list[dict[str, object]],
    list[dict[str, object]],
    dict[str, SimulationResult],
    DriftingCourse,
]:
    """Compare FixedExcitation, LoadAwareExcitation, and AdaptiveExcitation under friction drift."""
    device = Device()
    friction = Friction()
    config = (
        SimulationConfig(duration_s=7.0, sample_rate_hz=800.0, discard_s=0.0)
        if config is None
        else config
    )
    policies: dict[str, ExcitationPolicy] = {
        "fixed_40hz": FixedExcitation(force_amplitude_n=0.40, frequency_hz=40.0),
        "load_aware_40hz": LoadAwareExcitation(
            base_amplitude_n=0.40,
            boost_amplitude_n=0.48,
            frequency_hz=40.0,
        ),
        "adaptive_freq": AdaptiveExcitation(
            force_amplitude_n=0.40,
            initial_frequency_hz=40.0,
            min_frequency_hz=26.0,
            max_frequency_hz=48.0,
            step_hz=2.0,
            min_step_hz=0.5,
            update_interval_s=0.25,
            stroke_safety_ratio=0.88,
            stall_speed_mps=0.015,
        ),
    }

    representative_course = DriftingCourse(base_course=Course())
    representative_results = {
        label: simulate(device, friction, config=config, course=representative_course, policy=pol)
        for label, pol in policies.items()
    }

    rng = np.random.default_rng(seed)
    trial_rows: list[dict[str, object]] = []
    for trial_idx in range(trials):
        course = sample_drifting_course(rng)
        for label, pol in policies.items():
            res = simulate(device, friction, config=config, course=course, policy=pol)
            metrics = _evaluate_course_run(res, device, course)
            trial_rows.append(
                {
                    "trial": trial_idx,
                    "strategy": label,
                    "mid_friction_scale": course.mid_friction_scale,
                    "late_friction_scale": course.late_friction_scale,
                    **metrics,
                }
            )

    summary_rows: list[dict[str, object]] = []
    for label in policies:
        subset = [row for row in trial_rows if row["strategy"] == label]
        passes = sum(bool(row["passed"]) for row in subset)
        summary_rows.append(
            {
                "strategy": label,
                "trials": len(subset),
                "passes": passes,
                "pass_rate_pct": 100.0 * passes / len(subset),
                "median_progress_mm": float(np.median([row["final_progress_mm"] for row in subset])),
                "median_speed_mmps": float(np.median([row["net_speed_mmps"] for row in subset])),
                "mean_stall_fraction_pct": float(
                    np.mean([row["stall_fraction_pct"] for row in subset])
                ),
                "worst_stroke_mm": float(np.max([row["peak_stroke_mm"] for row in subset])),
                "median_energy_mj": float(np.median([row["input_energy_mj"] for row in subset])),
                "median_peak_wall_force_n": float(
                    np.median([row["peak_wall_force_n"] for row in subset])
                ),
            }
        )
    return trial_rows, summary_rows, representative_results, representative_course


def _write_rows(path: Path, rows: list[dict[str, object]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _plot_regime_and_adaptive(
    regime_rows: list[dict[str, float | bool | str]],
    rep_results: dict[str, SimulationResult],
    rep_course: DriftingCourse,
    output: Path,
) -> None:
    frequencies = sorted({float(row["frequency_hz"]) for row in regime_rows})
    ratios = sorted({float(row["asymmetry_ratio"]) for row in regime_rows})
    speed = np.array([float(row["average_speed_mmps"]) for row in regime_rows]).reshape(
        len(ratios), len(frequencies)
    )
    stroke = np.array([float(row["peak_stroke_mm"]) for row in regime_rows]).reshape(
        len(ratios), len(frequencies)
    )

    fig = plt.figure(figsize=(13.2, 5.4))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0], height_ratios=[1.15, 0.85], wspace=0.28, hspace=0.34)
    ax_map = fig.add_subplot(gs[:, 0])
    ax_pos = fig.add_subplot(gs[0, 1])
    ax_freq = fig.add_subplot(gs[1, 1], sharex=ax_pos)

    vmax = float(np.max(np.abs(speed)))
    mesh = ax_map.pcolormesh(
        frequencies,
        ratios,
        speed,
        shading="auto",
        cmap="RdBu_r",
        vmin=-vmax,
        vmax=vmax,
    )
    cbar = fig.colorbar(mesh, ax=ax_map, pad=0.02)
    cbar.set_label("steady-state net speed (mm/s)")

    # Contours for stall band (|v| <= 1 mm/s) and vibro-impact bifurcation (stroke = 4.0 mm).
    ax_map.contour(
        frequencies,
        ratios,
        speed,
        levels=[-1.0, 1.0],
        colors="black",
        linestyles="--",
        linewidths=1.2,
    )
    impact_cs = ax_map.contour(
        frequencies,
        ratios,
        stroke,
        levels=[4.0],
        colors="#111111",
        linestyles="-",
        linewidths=2.0,
    )
    ax_map.clabel(impact_cs, fmt={4.0: "stroke = 4 mm"}, fontsize=8.5, inline=True)

    ax_map.text(35.0, 0.72, "Backward slip", fontsize=9, fontweight="bold", color="#1b263b", ha="center")
    ax_map.text(
        36.0,
        1.00,
        "Stalled",
        fontsize=8.5,
        fontweight="bold",
        color="black",
        ha="center",
        va="center",
        bbox={"facecolor": "white", "alpha": 0.78, "edgecolor": "none", "pad": 1.5},
    )
    ax_map.text(
        35.5,
        1.62,
        "Periodic forward\n(stroke-safe)",
        fontsize=9,
        fontweight="bold",
        color="#222222",
        ha="center",
    )
    ax_map.text(
        18.2,
        1.64,
        "High-speed\nvibro-impact",
        fontsize=9,
        fontweight="bold",
        color="white",
        ha="center",
    )

    ax_map.set(
        xlabel="excitation frequency (Hz)",
        ylabel="friction asymmetry ratio ($F_{\\mathrm{back}} / F_{\\mathrm{fwd}}$)",
        title="Stick-slip regime & bifurcation map ($A = 0.25$ N)",
    )

    styles = {
        "fixed_40hz": ("Fixed 40 Hz (0.40 N)", "#6c757d", "--"),
        "load_aware_40hz": ("Load-aware 40 Hz (0.40–0.48 N)", "#e07a5f", "-."),
        "adaptive_freq": ("Adaptive frequency tracker (0.40 N)", "#1d6f8a", "-"),
    }
    for key, (label, color, ls) in styles.items():
        res = rep_results[key]
        ax_pos.plot(res.time_s, res.body_position_m * 1000.0, label=label, color=color, linestyle=ls, linewidth=2.0)

    ax_pos.axhline(rep_course.target_m * 1000.0, color="#2a9d8f", linestyle=":", linewidth=1.4, label="target (150 mm)")
    ax_pos.axhspan(
        rep_course.drift_start_m * 1000.0,
        rep_course.drift_end_m * 1000.0,
        color="#f4a261",
        alpha=0.16,
        label="high-friction zone (1.9x)",
    )
    ax_pos.set(ylabel="progress (mm)", title="Online frequency tracking under friction drift")
    ax_pos.grid(alpha=0.28)
    ax_pos.legend(loc="upper left", fontsize=8.0, frameon=True)

    adapt_res = rep_results["adaptive_freq"]
    ax_freq.plot(
        adapt_res.time_s,
        adapt_res.commanded_frequency_hz,
        color="#1d6f8a",
        linewidth=2.0,
        label="commanded frequency",
    )
    ax_freq.axhline(40.0, color="#6c757d", linestyle="--", linewidth=1.1, label="initial / fixed (40 Hz)")
    ax_freq.set(xlabel="time (s)", ylabel="frequency (Hz)")
    ax_freq.set_ylim(24.0, 44.0)
    ax_freq.grid(alpha=0.28)

    ax_stroke = ax_freq.twinx()
    ax_stroke.plot(
        adapt_res.time_s,
        np.abs(adapt_res.relative_position_m) * 1000.0,
        color="#c1121f",
        alpha=0.35,
        linewidth=0.9,
        label="|stroke|",
    )
    ax_stroke.axhline(4.0, color="#c1121f", linestyle=":", linewidth=1.1)
    ax_stroke.set_ylabel("|stroke| (mm)", color="#c1121f")
    ax_stroke.tick_params(axis="y", labelcolor="#c1121f")
    ax_stroke.set_ylim(0.0, 4.6)

    lines_f, labels_f = ax_freq.get_legend_handles_labels()
    lines_s, labels_s = ax_stroke.get_legend_handles_labels()
    ax_freq.legend(lines_f + lines_s, labels_f + labels_s, loc="upper right", fontsize=7.8, frameon=True)

    fig.subplots_adjust(left=0.06, right=0.93, top=0.92, bottom=0.11)
    fig.savefig(output, dpi=200)
    plt.close(fig)


def run(
    output_dir: Path,
    *,
    trials: int = 12,
    seed: int = 20261216,
) -> tuple[list[dict[str, float | bool | str]], list[dict[str, object]]]:
    """Generate stick-slip regime sweep, adaptive benchmark CSVs, and 2-panel figure."""
    output_dir.mkdir(parents=True, exist_ok=True)
    regime_rows = sweep_regime_map()
    _write_rows(output_dir / "regime_map.csv", regime_rows)

    trial_rows, summary_rows, rep_results, rep_course = run_adaptive_benchmark(
        trials=trials, seed=seed
    )
    _write_rows(output_dir / "adaptive_benchmark_trials.csv", trial_rows)
    _write_rows(output_dir / "adaptive_benchmark_summary.csv", summary_rows)
    _plot_regime_and_adaptive(
        regime_rows,
        rep_results,
        rep_course,
        output_dir / "regime_map_and_adaptive.png",
    )
    return regime_rows, summary_rows


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    parser.add_argument("--trials", type=int, default=12)
    parser.add_argument("--seed", type=int, default=20261216)
    arguments = parser.parse_args()
    run(arguments.output_dir, trials=arguments.trials, seed=arguments.seed)


if __name__ == "__main__":
    main()
