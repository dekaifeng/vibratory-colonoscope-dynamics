"""Numerical integration of the coupled body/oscillator dynamics."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp

from .control import AdaptiveExcitation, ExcitationPolicy, FixedExcitation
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
    commanded_frequency_hz: np.ndarray | None = None


def _simulate_adaptive(
    device: Device,
    friction: Friction,
    config: SimulationConfig,
    course: Course | CenterlineCourse | None,
    policy: AdaptiveExcitation,
) -> SimulationResult:
    count = round(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, count)
    tracker = policy.make_tracker()
    local_friction_fn = getattr(course, "local_friction", None)

    state = np.zeros(4, dtype=float)
    states = np.empty((4, count), dtype=float)
    drive = np.empty(count, dtype=float)
    resistance = np.empty(count, dtype=float)
    environment_force = np.empty(count, dtype=float)
    amplitudes = np.empty(count, dtype=float)
    frequencies = np.empty(count, dtype=float)

    window_s = policy.update_interval_s
    start_idx = 0
    while start_idx < count:
        t_start = float(time_s[start_idx])
        t_end_target = min(config.duration_s, t_start + window_s)
        end_idx = int(np.searchsorted(time_s, t_end_target, side="right")) - 1
        end_idx = max(end_idx, start_idx)
        if end_idx == start_idx and start_idx < count - 1:
            end_idx = start_idx + 1
        t_window = time_s[start_idx : end_idx + 1]
        t_end = float(t_window[-1])

        def derivative(time: float, y: np.ndarray) -> tuple[float, float, float, float]:
            position, body_velocity, relative_position, relative_velocity = y
            env_load = 0.0 if course is None else course.load_magnitude(position)
            act_force = tracker.force(time, env_load, body_velocity)
            coupling = coupling_force(relative_position, relative_velocity, device)
            local_fric = (
                friction if local_friction_fn is None else local_friction_fn(position, friction)
            )
            fric = friction_force(body_velocity, local_fric)
            env_force = 0.0 if course is None else course.resistance_force(position, body_velocity)
            body_acc = (-act_force + coupling - fric - env_force) / device.body_mass_kg
            mass_acc = (act_force - coupling) / device.oscillator_mass_kg
            return body_velocity, body_acc, relative_velocity, mass_acc - body_acc

        if t_end > t_start:
            solution = solve_ivp(
                derivative,
                (t_start, t_end),
                state,
                t_eval=t_window,
                rtol=2e-7,
                atol=1e-9,
                max_step=min(1.0 / (60.0 * max(tracker.frequency_hz, 1.0)), 0.001),
            )
            if not solution.success or not np.all(np.isfinite(solution.y)):
                raise RuntimeError(f"integration failed: {solution.message}")
            window_y = solution.y
        else:
            window_y = state[:, None]

        sl = slice(start_idx, end_idx + 1)
        states[:, sl] = window_y
        pos_w = window_y[0]
        vel_w = window_y[1]
        rel_w = window_y[2]
        freq_now = tracker.frequency_hz
        frequencies[sl] = freq_now
        for offset, (t_val, p_val, v_val) in enumerate(zip(t_window, pos_w, vel_w)):
            idx = start_idx + offset
            env_load = 0.0 if course is None else course.load_magnitude(float(p_val))
            amplitudes[idx] = tracker.amplitude(env_load, float(v_val))
            drive[idx] = tracker.force(float(t_val), env_load, float(v_val))
            local_fric = (
                friction
                if local_friction_fn is None
                else local_friction_fn(float(p_val), friction)
            )
            resistance[idx] = friction_force(float(v_val), local_fric)
            environment_force[idx] = (
                0.0 if course is None else course.resistance_force(float(p_val), float(v_val))
            )

        state = window_y[:, -1].copy()
        dt_actual = t_end - t_start
        if dt_actual > 0.0 and end_idx < count - 1:
            tracker.update(
                dt_actual,
                float(pos_w[-1] - pos_w[0]),
                float(np.max(np.abs(rel_w))),
                device.stroke_limit_m,
            )

        if end_idx >= count - 1:
            break
        start_idx = end_idx

    return SimulationResult(
        time_s,
        *states,
        drive,
        resistance,
        environment_force,
        amplitudes,
        frequencies,
    )


def simulate(
    device: Device | None = None,
    friction: Friction | None = None,
    actuation: Actuation | None = None,
    config: SimulationConfig | None = None,
    course: Course | CenterlineCourse | None = None,
    policy: ExcitationPolicy | None = None,
) -> SimulationResult:
    device = Device() if device is None else device
    friction = Friction() if friction is None else friction
    actuation = Actuation() if actuation is None else actuation
    config = SimulationConfig() if config is None else config
    policy = FixedExcitation.from_actuation(actuation) if policy is None else policy

    if isinstance(policy, AdaptiveExcitation):
        return _simulate_adaptive(device, friction, config, course, policy)

    count = round(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, count)
    local_friction_fn = getattr(course, "local_friction", None)

    def derivative(time: float, state: np.ndarray) -> tuple[float, float, float, float]:
        position, body_velocity, relative_position, relative_velocity = state
        environment_load = 0.0 if course is None else course.load_magnitude(position)
        drive = policy.force(time, environment_load, body_velocity)
        coupling = coupling_force(relative_position, relative_velocity, device)
        local_fric = (
            friction if local_friction_fn is None else local_friction_fn(position, friction)
        )
        resistance = friction_force(body_velocity, local_fric)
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
        rtol=2e-7,
        atol=1e-9,
        max_step=min(1.0 / (60.0 * policy.frequency_hz), 0.001),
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
    resistance = np.array(
        [
            friction_force(
                velocity,
                friction if local_friction_fn is None else local_friction_fn(position, friction),
            )
            for position, velocity in zip(positions, velocities)
        ]
    )
    environment_force = np.array(
        [
            0.0 if course is None else course.resistance_force(position, velocity)
            for position, velocity in zip(positions, velocities)
        ]
    )
    frequencies = np.full_like(time_s, policy.frequency_hz)
    return SimulationResult(
        time_s,
        *solution.y,
        drive,
        resistance,
        environment_force,
        amplitudes,
        frequencies,
    )
