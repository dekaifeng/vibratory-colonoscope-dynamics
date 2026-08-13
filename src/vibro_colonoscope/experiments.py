"""Run the nominal case, design-space sweep, and friction robustness study."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .metrics import summarize
from .model import Actuation, Device, Friction, SimulationConfig
from .simulation import SimulationResult, simulate


def _write_rows(path: Path, rows: list[dict[str, float | bool]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _plot_nominal(result: SimulationResult, output: Path) -> None:
    figure, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    axes[0].plot(result.time_s, result.body_position_m * 1000.0)
    axes[0].set_ylabel("progress (mm)")
    axes[1].plot(result.time_s, result.body_velocity_mps * 1000.0)
    axes[1].set_ylabel("speed (mm/s)")
    axes[2].plot(result.time_s, result.relative_position_m * 1000.0)
    axes[2].axhline(4.0, color="tab:red", linestyle="--", linewidth=1)
    axes[2].axhline(-4.0, color="tab:red", linestyle="--", linewidth=1)
    axes[2].set(ylabel="oscillator stroke (mm)", xlabel="time (s)")
    for axis in axes:
        axis.grid(alpha=0.3)
    figure.suptitle("Nominal vibro-driven surrogate response")
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def _plot_sweep(
    rows: list[dict[str, float | bool]],
    selected: dict[str, float | bool],
    output: Path,
) -> None:
    frequencies = sorted({float(row["frequency_hz"]) for row in rows})
    amplitudes = sorted({float(row["force_amplitude_n"]) for row in rows})
    speed = np.ma.array(
        [float(row["average_speed_mmps"]) for row in rows],
        mask=[bool(row["stroke_limit_exceeded"]) for row in rows],
        dtype=float,
    ).reshape(len(amplitudes), len(frequencies))
    figure, axis = plt.subplots(figsize=(8, 4.8))
    image = axis.imshow(
        speed,
        origin="lower",
        aspect="auto",
        extent=(frequencies[0], frequencies[-1], amplitudes[0], amplitudes[-1]),
        cmap="viridis",
    )
    figure.colorbar(image, ax=axis, label="average forward speed (mm/s)")
    axis.set(xlabel="frequency (Hz)", ylabel="force amplitude (N)", title="Design-space sweep")
    axis.scatter(
        float(selected["frequency_hz"]),
        float(selected["force_amplitude_n"]),
        marker="*",
        s=180,
        color="tab:red",
        edgecolor="white",
        label="selected feasible point",
    )
    axis.legend(loc="upper right")
    figure.tight_layout()
    figure.savefig(output, dpi=180)
    plt.close(figure)


def run(
    output_dir: Path,
    *,
    config: SimulationConfig | None = None,
    frequencies: np.ndarray | None = None,
    amplitudes: np.ndarray | None = None,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    figure_dir = output_dir / "figures"
    figure_dir.mkdir(exist_ok=True)
    device = Device()
    friction = Friction()
    config = SimulationConfig() if config is None else config
    nominal_actuation = Actuation()
    nominal = simulate(device, friction, nominal_actuation, config)
    nominal_metrics = summarize(nominal, device, friction, nominal_actuation, config)
    _write_rows(output_dir / "nominal_metrics.csv", [nominal_metrics])
    _plot_nominal(nominal, figure_dir / "nominal_response.png")

    frequencies = np.arange(10.0, 61.0, 5.0) if frequencies is None else frequencies
    amplitudes = np.arange(0.10, 0.51, 0.05) if amplitudes is None else amplitudes
    sweep_rows: list[dict[str, float | bool]] = []
    for amplitude in amplitudes:
        for frequency in frequencies:
            actuation = Actuation(float(amplitude), float(frequency))
            result = simulate(device, friction, actuation, config)
            sweep_rows.append(summarize(result, device, friction, actuation, config))
    design_limit_mm = 0.95 * device.stroke_limit_m * 1000.0
    feasible = [
        row
        for row in sweep_rows
        if not bool(row["stroke_limit_exceeded"])
        and float(row["peak_stroke_mm"]) <= design_limit_mm
    ]
    best = max(feasible, key=lambda row: float(row["average_speed_mmps"]))
    _write_rows(output_dir / "design_space.csv", sweep_rows)
    _plot_sweep(sweep_rows, best, figure_dir / "design_space.png")
    best_actuation = Actuation(float(best["force_amplitude_n"]), float(best["frequency_hz"]))
    robustness_rows = []
    for scale in (0.8, 1.0, 1.2):
        varied = replace(
            friction,
            forward_static_n=friction.forward_static_n * scale,
            forward_coulomb_n=friction.forward_coulomb_n * scale,
            backward_static_n=friction.backward_static_n * scale,
            backward_coulomb_n=friction.backward_coulomb_n * scale,
        )
        row = summarize(
            simulate(device, varied, best_actuation, config),
            device,
            varied,
            best_actuation,
            config,
        )
        row = {"friction_scale": scale, **row}
        robustness_rows.append(row)
    _write_rows(output_dir / "friction_robustness.csv", robustness_rows)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    arguments = parser.parse_args()
    run(arguments.output_dir)


if __name__ == "__main__":
    main()
