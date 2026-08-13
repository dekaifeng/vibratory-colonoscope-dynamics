"""Excitation policies for fixed and load-aware vibration studies."""

from __future__ import annotations

from dataclasses import dataclass
from math import pi, sin
from typing import Protocol

from .model import Actuation


class ExcitationPolicy(Protocol):
    frequency_hz: float

    def validate(self) -> None: ...

    def amplitude(self, load_n: float, velocity_mps: float) -> float: ...

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float: ...


@dataclass(frozen=True)
class FixedExcitation:
    """Apply one sinusoidal operating point throughout the course."""

    force_amplitude_n: float = 0.40
    frequency_hz: float = 30.0
    phase_rad: float = 0.0

    @classmethod
    def from_actuation(cls, actuation: Actuation) -> FixedExcitation:
        return cls(actuation.force_amplitude_n, actuation.frequency_hz, actuation.phase_rad)

    def validate(self) -> None:
        Actuation(self.force_amplitude_n, self.frequency_hz, self.phase_rad).validate()

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        del load_n, velocity_mps
        return self.force_amplitude_n

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        amplitude = self.amplitude(load_n, velocity_mps)
        return amplitude * sin(2.0 * pi * self.frequency_hz * time_s + self.phase_rad)


@dataclass(frozen=True)
class LoadAwareExcitation:
    """Increase amplitude smoothly when the estimated local load rises."""

    base_amplitude_n: float = 0.40
    boost_amplitude_n: float = 0.48
    frequency_hz: float = 30.0
    phase_rad: float = 0.0
    load_onset_n: float = 0.030
    full_boost_load_n: float = 0.080

    def validate(self) -> None:
        if not 0.0 <= self.base_amplitude_n <= self.boost_amplitude_n:
            raise ValueError("amplitudes must be nonnegative and boost must not be lower than base")
        if self.frequency_hz <= 0.0:
            raise ValueError("frequency must be positive")
        if not 0.0 <= self.load_onset_n < self.full_boost_load_n:
            raise ValueError("load thresholds must be nonnegative and increasing")

    def amplitude(self, load_n: float, velocity_mps: float) -> float:
        del velocity_mps
        fraction = (load_n - self.load_onset_n) / (self.full_boost_load_n - self.load_onset_n)
        fraction = min(1.0, max(0.0, fraction))
        smooth_fraction = fraction * fraction * (3.0 - 2.0 * fraction)
        return self.base_amplitude_n + smooth_fraction * (
            self.boost_amplitude_n - self.base_amplitude_n
        )

    def force(self, time_s: float, load_n: float, velocity_mps: float) -> float:
        amplitude = self.amplitude(load_n, velocity_mps)
        return amplitude * sin(2.0 * pi * self.frequency_hz * time_s + self.phase_rad)
