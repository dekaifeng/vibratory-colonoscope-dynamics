"""Excitation policies for fixed, load-aware, and adaptive vibration studies."""

from __future__ import annotations

from dataclasses import dataclass
from math import pi, sin
from typing import Protocol

from .model import Actuation


class ExcitationPolicy(Protocol):
    frequency_hz: float

    def amplitude(self, load_n: float, velocity_mps: float) -> float: ...

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float: ...


@dataclass(frozen=True)
class FixedExcitation:
    """Apply a constant sinusoidal excitation throughout the course."""

    force_amplitude_n: float = 0.40
    frequency_hz: float = 30.0
    phase_rad: float = 0.0

    @classmethod
    def from_actuation(cls, actuation: Actuation) -> FixedExcitation:
        return cls(actuation.force_amplitude_n, actuation.frequency_hz, actuation.phase_rad)

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        return self.force_amplitude_n

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        amplitude = self.amplitude(load_n, velocity_mps)
        return amplitude * sin(2.0 * pi * self.frequency_hz * time_s + self.phase_rad)


@dataclass(frozen=True)
class LoadAwareExcitation:
    """Smoothly increase excitation amplitude as local load rises."""

    base_amplitude_n: float = 0.40
    boost_amplitude_n: float = 0.48
    frequency_hz: float = 30.0
    phase_rad: float = 0.0
    load_onset_n: float = 0.030
    full_boost_load_n: float = 0.080

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        fraction = (load_n - self.load_onset_n) / (self.full_boost_load_n - self.load_onset_n)
        fraction = min(1.0, max(0.0, fraction))
        smooth_fraction = fraction * fraction * (3.0 - 2.0 * fraction)
        return self.base_amplitude_n + smooth_fraction * (
            self.boost_amplitude_n - self.base_amplitude_n
        )

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        amplitude = self.amplitude(load_n, velocity_mps)
        return amplitude * sin(2.0 * pi * self.frequency_hz * time_s + self.phase_rad)


class AdaptiveTracker:
    """Online extremum-seeking frequency state updated over sliding time windows."""

    def __init__(self, policy: AdaptiveExcitation) -> None:
        self.policy = policy
        self.frequency_hz = min(
            policy.max_frequency_hz, max(policy.min_frequency_hz, policy.initial_frequency_hz)
        )
        self.phase_rad = policy.phase_rad
        self.window_start_s = 0.0
        self.step_hz = policy.step_hz
        self.direction = -1.0
        self.prev_speed_mps: float | None = None

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        return self.policy.force_amplitude_n

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        elapsed = time_s - self.window_start_s
        return self.policy.force_amplitude_n * sin(
            2.0 * pi * self.frequency_hz * elapsed + self.phase_rad
        )

    def update(
        self,
        dt_s: float,
        displacement_m: float,
        peak_stroke_m: float,
        stroke_limit_m: float,
    ) -> float:
        """Adjust excitation frequency from realized window speed and stroke margin."""
        speed_mps = displacement_m / dt_s if dt_s > 0.0 else 0.0
        self.phase_rad = (self.phase_rad + 2.0 * pi * self.frequency_hz * dt_s) % (2.0 * pi)
        self.window_start_s += dt_s

        safety_limit_m = self.policy.stroke_safety_ratio * stroke_limit_m
        if peak_stroke_m > safety_limit_m:
            backoff = max(self.step_hz, 0.75 * self.policy.step_hz)
            self.direction = 1.0
            self.frequency_hz = min(self.policy.max_frequency_hz, self.frequency_hz + backoff)
            self.step_hz = max(self.policy.min_step_hz, 0.75 * self.step_hz)
            self.prev_speed_mps = speed_mps
            return self.frequency_hz

        if self.prev_speed_mps is None:
            self.direction = -1.0
        elif speed_mps < self.policy.stall_speed_mps or speed_mps < 0.85 * self.prev_speed_mps:
            if peak_stroke_m < 0.82 * stroke_limit_m:
                self.direction = -1.0
                self.step_hz = self.policy.step_hz
            else:
                self.direction = -self.direction
                self.step_hz = max(self.policy.min_step_hz, 0.7 * self.step_hz)
        elif speed_mps >= self.prev_speed_mps - 2e-4:
            if self.direction < 0.0 and peak_stroke_m > 0.85 * stroke_limit_m:
                self.step_hz = self.policy.min_step_hz
        else:
            self.direction = -self.direction
            self.step_hz = max(self.policy.min_step_hz, 0.5 * self.step_hz)

        candidate = self.frequency_hz + self.direction * self.step_hz
        self.frequency_hz = min(
            self.policy.max_frequency_hz, max(self.policy.min_frequency_hz, candidate)
        )
        self.prev_speed_mps = speed_mps
        return self.frequency_hz


@dataclass(frozen=True)
class AdaptiveExcitation:
    """Online extremum-seeking frequency tracker with stroke-safety backoff."""

    force_amplitude_n: float = 0.40
    initial_frequency_hz: float = 40.0
    min_frequency_hz: float = 20.0
    max_frequency_hz: float = 50.0
    step_hz: float = 2.0
    min_step_hz: float = 0.5
    update_interval_s: float = 0.25
    stroke_safety_ratio: float = 0.90
    stall_speed_mps: float = 0.012
    phase_rad: float = 0.0

    @property
    def frequency_hz(self) -> float:
        return self.initial_frequency_hz

    def make_tracker(self) -> AdaptiveTracker:
        return AdaptiveTracker(self)

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        return self.force_amplitude_n

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        return self.force_amplitude_n * sin(
            2.0 * pi * self.initial_frequency_hz * time_s + self.phase_rad
        )
