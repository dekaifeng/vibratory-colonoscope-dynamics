import numpy as np

from vibro_colonoscope.geometry import Centerline, CenterlineCourse


def test_centerline_coordinates_preserve_arc_length() -> None:
    centerline = Centerline()
    progress = np.linspace(0.0, 0.15, 1001)
    x, y = centerline.coordinates(progress)
    segment_lengths = np.hypot(np.diff(x), np.diff(y))
    assert np.isclose(np.sum(segment_lengths), progress[-1], rtol=2e-5)
    assert np.max(np.abs(y)) > 0.005


def test_curvature_course_load_is_finite_and_spatially_variable() -> None:
    course = CenterlineCourse()
    loads = np.array([course.load_magnitude(value) for value in np.linspace(0.0, 0.15, 100)])
    assert np.all(np.isfinite(loads))
    assert np.ptp(loads) > 0.02
    assert course.resistance_force(0.05, 0.01) > 0.0
