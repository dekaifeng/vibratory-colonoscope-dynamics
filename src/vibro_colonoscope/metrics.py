"""Performance and constraint metrics for a simulated operating point."""

from __future__ import annotations

import numpy as np
from scipy.integrate import trapezoid

from .model import Actuation, Device, Friction, SimulationConfig
from .simulation import SimulationResult


def summarize(
    result: SimulationResult,
    device: Device,
    friction: Friction,
    actuation: Actuation,
    config: SimulationConfig,
) -> dict[str, float | bool]:
    mask = result.time_s >= config.discard_s
    time = result.time_s[mask]
    velocity = result.body_velocity_mps[mask]
    relative_velocity = result.relative_velocity_mps[mask]
    drive = result.actuator_force_n[mask]
    oscillator_absolute_velocity = velocity + relative_velocity
    average_speed = float(trapezoid(velocity, time) / (time[-1] - time[0]))
    input_power = float(np.mean(np.abs(drive * oscillator_absolute_velocity)))
    representative_resistance_n = 0.5 * (
        friction.forward_coulomb_n + friction.backward_coulomb_n
    )
    useful_power = max(0.0, average_speed) * representative_resistance_n
    # Mechanical travel is a safety/design constraint, so include startup.
    peak_stroke = float(np.max(np.abs(result.relative_position_m)))
    return {
        "frequency_hz": actuation.frequency_hz,
        "force_amplitude_n": actuation.force_amplitude_n,
        "average_speed_mmps": average_speed * 1000.0,
        "net_progress_mm": float(result.body_position_m[-1] * 1000.0),
        "peak_body_speed_mmps": float(np.max(np.abs(velocity)) * 1000.0),
        "peak_stroke_mm": peak_stroke * 1000.0,
        "mean_input_power_mw": input_power * 1000.0,
        "transport_efficiency_pct": 100.0 * useful_power / input_power if input_power else 0.0,
        "stroke_limit_exceeded": peak_stroke > device.stroke_limit_m,
    }
