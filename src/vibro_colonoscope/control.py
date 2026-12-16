"""Excitation policies for fixed and load-aware vibration studies."""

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
