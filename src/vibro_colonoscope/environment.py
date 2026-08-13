"""Spatial resistance profiles for synthetic colon-course experiments."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import exp, pi, sin, tanh


@dataclass(frozen=True)
class Fold:
    """A smooth, localized increase in axial resistance."""

    center_m: float
    width_m: float
    peak_drag_n: float

    def validate(self) -> None:
        if self.center_m < 0.0 or self.width_m <= 0.0 or self.peak_drag_n < 0.0:
            raise ValueError("fold center/width/drag must define a nonnegative finite course")

    def drag_magnitude(self, position_m: float) -> float:
        coordinate = (position_m - self.center_m) / self.width_m
        return self.peak_drag_n * exp(-0.5 * coordinate * coordinate)


def _default_folds() -> tuple[Fold, ...]:
    return (
        Fold(0.050, 0.0050, 0.050),
        Fold(0.100, 0.0060, 0.065),
        Fold(0.145, 0.0045, 0.055),
    )


@dataclass(frozen=True)
class Course:
    """One-dimensional proxy for curved, folded anatomy.

    The course adds distributed curvature drag and Gaussian fold loads to the
    baseline asymmetric contact friction. It is deliberately a reduced-order
    engineering surrogate, not an anatomical or tissue-contact model.
    """

    target_m: float = 0.150
    curvature_drag_n: float = 0.025
    curvature_wavelength_m: float = 0.090
    regularization_velocity_mps: float = 0.0005
    folds: tuple[Fold, ...] = field(default_factory=_default_folds)

    def validate(self) -> None:
        if self.target_m <= 0.0 or self.curvature_wavelength_m <= 0.0:
            raise ValueError("course length and curvature wavelength must be positive")
        if self.curvature_drag_n < 0.0 or self.regularization_velocity_mps <= 0.0:
            raise ValueError("drag must be nonnegative and velocity scale must be positive")
        for fold in self.folds:
            fold.validate()

    def load_magnitude(self, position_m: float) -> float:
        """Return the local additional resistance magnitude in newtons."""
        position = max(0.0, position_m)
        curvature = self.curvature_drag_n * (
            0.25 + 0.75 * sin(pi * position / self.curvature_wavelength_m) ** 2
        )
        return curvature + sum(fold.drag_magnitude(position) for fold in self.folds)

    def resistance_force(self, position_m: float, velocity_mps: float) -> float:
        """Return a smooth force opposing instantaneous axial motion."""
        direction = tanh(velocity_mps / self.regularization_velocity_mps)
        return self.load_magnitude(position_m) * direction
