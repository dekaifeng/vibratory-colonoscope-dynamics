"""Arc-length centerlines and curvature-derived resistance surrogates."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, pi, sin, tanh

import numpy as np
from scipy.integrate import cumulative_trapezoid

from .environment import Fold


@dataclass(frozen=True)
class HarmonicBend:
    """One harmonic contribution to centerline heading."""

    heading_amplitude_rad: float
    wavelength_m: float
    phase_rad: float = 0.0

    def validate(self) -> None:
        if self.wavelength_m <= 0.0:
            raise ValueError("bend wavelength must be positive")
        if abs(self.heading_amplitude_rad) >= 0.5 * pi:
            raise ValueError("heading amplitude must remain below pi/2")


def _default_bends() -> tuple[HarmonicBend, ...]:
    return (
        HarmonicBend(0.42, 0.180, 0.0),
        HarmonicBend(0.16, 0.075, 0.7),
    )


@dataclass(frozen=True)
class Centerline:
    """Planar path parameterized by arc-length progress ``s``."""

    bends: tuple[HarmonicBend, ...] = field(default_factory=_default_bends)

    def validate(self) -> None:
        if not self.bends:
            raise ValueError("centerline must contain at least one bend")
        for bend in self.bends:
            bend.validate()

    def heading_rad(self, progress_m: float) -> float:
        progress = max(0.0, progress_m)
        return sum(
            bend.heading_amplitude_rad
            * sin(2.0 * pi * progress / bend.wavelength_m + bend.phase_rad)
            for bend in self.bends
        )

    def curvature_per_m(self, progress_m: float) -> float:
        progress = max(0.0, progress_m)
        return sum(
            bend.heading_amplitude_rad
            * (2.0 * pi / bend.wavelength_m)
            * cos(2.0 * pi * progress / bend.wavelength_m + bend.phase_rad)
            for bend in self.bends
        )

    def coordinates(self, progress_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Integrate the unit tangent to Cartesian coordinates."""
        values = np.asarray(progress_m, dtype=float)
        if values.ndim != 1 or values.size < 2 or np.any(np.diff(values) <= 0.0):
            raise ValueError("progress samples must be a strictly increasing 1-D array")
        headings = np.array([self.heading_rad(value) for value in values])
        x = np.concatenate(([0.0], cumulative_trapezoid(np.cos(headings), values)))
        y = np.concatenate(([0.0], cumulative_trapezoid(np.sin(headings), values)))
        return x, y


def _default_geometric_folds() -> tuple[Fold, ...]:
    return (
        Fold(0.048, 0.0050, 0.045),
        Fold(0.098, 0.0060, 0.060),
        Fold(0.143, 0.0045, 0.050),
    )


@dataclass(frozen=True)
class CenterlineCourse:
    """Course whose distributed load is derived from planar curvature."""

    target_m: float = 0.150
    centerline: Centerline = field(default_factory=Centerline)
    base_drag_n: float = 0.005
    curvature_drag_gain_nm: float = 0.0022
    regularization_velocity_mps: float = 0.0005
    folds: tuple[Fold, ...] = field(default_factory=_default_geometric_folds)

    def validate(self) -> None:
        if self.target_m <= 0.0:
            raise ValueError("course target must be positive")
        if self.base_drag_n < 0.0 or self.curvature_drag_gain_nm < 0.0:
            raise ValueError("course drag parameters cannot be negative")
        if self.regularization_velocity_mps <= 0.0:
            raise ValueError("course velocity scale must be positive")
        self.centerline.validate()
        for fold in self.folds:
            fold.validate()

    def load_magnitude(self, position_m: float) -> float:
        position = max(0.0, position_m)
        curvature_load = self.curvature_drag_gain_nm * abs(
            self.centerline.curvature_per_m(position)
        )
        return self.base_drag_n + curvature_load + sum(
            fold.drag_magnitude(position) for fold in self.folds
        )

    def resistance_force(self, position_m: float, velocity_mps: float) -> float:
        direction = tanh(velocity_mps / self.regularization_velocity_mps)
        return self.load_magnitude(position_m) * direction
