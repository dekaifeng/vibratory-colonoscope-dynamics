"""Numerical integration of the coupled body/oscillator dynamics."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp

from .control import ExcitationPolicy, FixedExcitation
from .environment import Course
from .geometry import CenterlineCourse
from .model import Actuation, Device, Friction, SimulationConfig, coupling_force, friction_force


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    body_position_m: np.ndarray
    body_velocity_mps: np.ndarray
    relative_position_m: np.ndarray
    relative_velocity_mps: np.ndarray
    actuator_force_n: np.ndarray
    friction_force_n: np.ndarray
    environment_force_n: np.ndarray
    commanded_amplitude_n: np.ndarray


def simulate(
    device: Device | None = None,
    friction: Friction | None = None,
    actuation: Actuation | None = None,
    config: SimulationConfig | None = None,
    course: Course | CenterlineCourse | None = None,
    policy: ExcitationPolicy | None = None,
    *,
    rtol: float = 2e-7,
    atol: float = 1e-9,
    max_step_s: float | None = None,
) -> SimulationResult:
    device = Device() if device is None else device
    friction = Friction() if friction is None else friction
    actuation = Actuation() if actuation is None else actuation
    config = SimulationConfig() if config is None else config
    device.validate()
    friction.validate()
    actuation.validate()
    config.validate()
    if any(not math.isfinite(value) or value <= 0 for value in (rtol, atol)):
        raise ValueError("integration tolerances must be finite and positive")
    if max_step_s is not None and (not math.isfinite(max_step_s) or max_step_s <= 0):
        raise ValueError("max_step_s must be finite and positive")
    if course is not None:
        course.validate()
    policy = FixedExcitation.from_actuation(actuation) if policy is None else policy
    policy.validate()
    count = round(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, count)

    def derivative(time: float, state: np.ndarray) -> tuple[float, float, float, float]:
        position, body_velocity, relative_position, relative_velocity = state
        environment_load = 0.0 if course is None else course.load_magnitude(position)
        drive = policy.force(time, environment_load, body_velocity)
        coupling = coupling_force(relative_position, relative_velocity, device)
        resistance = friction_force(body_velocity, friction)
        environment_force = (
            0.0 if course is None else course.resistance_force(position, body_velocity)
        )
        body_acceleration = (
            -drive + coupling - resistance - environment_force
        ) / device.body_mass_kg
        mass_acceleration = (drive - coupling) / device.oscillator_mass_kg
        relative_acceleration = mass_acceleration - body_acceleration
        return body_velocity, body_acceleration, relative_velocity, relative_acceleration

    solution = solve_ivp(
        derivative,
        (0.0, config.duration_s),
        np.zeros(4),
        t_eval=time_s,
        rtol=rtol,
        atol=atol,
        max_step=(min(1.0 / (60.0 * policy.frequency_hz), 0.001)
                  if max_step_s is None else max_step_s),
    )
    if not solution.success or not np.all(np.isfinite(solution.y)):
        raise RuntimeError(f"integration failed: {solution.message}")
    positions = solution.y[0]
    velocities = solution.y[1]
    loads = np.array(
        [0.0 if course is None else course.load_magnitude(value) for value in positions]
    )
    amplitudes = np.array(
        [policy.amplitude(load, velocity) for load, velocity in zip(loads, velocities)]
    )
    drive = np.array(
        [
            policy.force(time, load, velocity)
            for time, load, velocity in zip(time_s, loads, velocities)
        ]
    )
    resistance = np.array([friction_force(value, friction) for value in solution.y[1]])
    environment_force = np.array(
        [
            0.0 if course is None else course.resistance_force(position, velocity)
            for position, velocity in zip(positions, velocities)
        ]
    )
    return SimulationResult(
        time_s,
        *solution.y,
        drive,
        resistance,
        environment_force,
        amplitudes,
    )
