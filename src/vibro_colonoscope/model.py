"""Parameters and forces for a one-dimensional inertial-drive surrogate."""

from __future__ import annotations

from dataclasses import dataclass
from math import exp, pi, sin, tanh


@dataclass(frozen=True)
class Device:
    body_mass_kg: float = 0.045
    oscillator_mass_kg: float = 0.012
    spring_n_per_m: float = 95.0
    damping_ns_per_m: float = 0.12
    stroke_limit_m: float = 0.004
    end_stop_n_per_m: float = 3000.0
    end_stop_damping_ns_per_m: float = 0.8

    def validate(self) -> None:
        values = (
            self.body_mass_kg,
            self.oscillator_mass_kg,
            self.spring_n_per_m,
            self.stroke_limit_m,
            self.end_stop_n_per_m,
        )
        if any(value <= 0.0 for value in values):
            raise ValueError("masses, stiffnesses, and stroke limit must be positive")
        if self.damping_ns_per_m < 0.0 or self.end_stop_damping_ns_per_m < 0.0:
            raise ValueError("damping values cannot be negative")


@dataclass(frozen=True)
class Friction:
    forward_static_n: float = 0.085
    forward_coulomb_n: float = 0.060
    backward_static_n: float = 0.150
    backward_coulomb_n: float = 0.115
    stribeck_velocity_mps: float = 0.006
    regularization_velocity_mps: float = 0.0005
    viscous_ns_per_m: float = 0.025

    def validate(self) -> None:
        if min(vars(self).values()) < 0.0:
            raise ValueError("friction parameters cannot be negative")
        if self.forward_static_n < self.forward_coulomb_n:
            raise ValueError("forward static friction must be at least Coulomb friction")
        if self.backward_static_n < self.backward_coulomb_n:
            raise ValueError("backward static friction must be at least Coulomb friction")
        if self.stribeck_velocity_mps <= 0.0 or self.regularization_velocity_mps <= 0.0:
            raise ValueError("friction velocity scales must be positive")


@dataclass(frozen=True)
class Actuation:
    force_amplitude_n: float = 0.40
    frequency_hz: float = 30.0
    phase_rad: float = 0.0

    def validate(self) -> None:
        if self.force_amplitude_n < 0.0 or self.frequency_hz <= 0.0:
            raise ValueError("amplitude must be nonnegative and frequency must be positive")

    def force(self, time_s: float) -> float:
        return self.force_amplitude_n * sin(2.0 * pi * self.frequency_hz * time_s + self.phase_rad)


@dataclass(frozen=True)
class SimulationConfig:
    duration_s: float = 4.0
    sample_rate_hz: float = 1000.0
    discard_s: float = 1.0

    def validate(self) -> None:
        if self.duration_s <= 0.0 or self.sample_rate_hz <= 0.0:
            raise ValueError("duration and sample rate must be positive")
        if not 0.0 <= self.discard_s < self.duration_s:
            raise ValueError("discard time must lie inside the simulation")


def friction_force(velocity_mps: float, parameters: Friction) -> float:
    """Regularized asymmetric Stribeck force opposing body velocity."""
    weight = 0.5 * (1.0 + tanh(velocity_mps / parameters.regularization_velocity_mps))
    static = (
        weight * parameters.forward_static_n + (1.0 - weight) * parameters.backward_static_n
    )
    coulomb = (
        weight * parameters.forward_coulomb_n
        + (1.0 - weight) * parameters.backward_coulomb_n
    )
    magnitude = coulomb + (static - coulomb) * exp(
        -(abs(velocity_mps) / parameters.stribeck_velocity_mps) ** 2
    )
    return magnitude * tanh(
        velocity_mps / parameters.regularization_velocity_mps
    ) + parameters.viscous_ns_per_m * velocity_mps


def coupling_force(relative_m: float, relative_velocity_mps: float, device: Device) -> float:
    force = device.spring_n_per_m * relative_m + device.damping_ns_per_m * relative_velocity_mps
    overtravel_m = max(0.0, abs(relative_m) - device.stroke_limit_m)
    if overtravel_m:
        direction = 1.0 if relative_m >= 0.0 else -1.0
        outward_velocity = max(0.0, direction * relative_velocity_mps)
        force += direction * (
            device.end_stop_n_per_m * overtravel_m
            + device.end_stop_damping_ns_per_m * outward_velocity
        )
    return force
