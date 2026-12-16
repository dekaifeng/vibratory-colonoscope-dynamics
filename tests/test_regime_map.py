import numpy as np

from vibro_colonoscope import (
    AdaptiveExcitation,
    Course,
    Device,
    FixedExcitation,
    Friction,
    SimulationConfig,
    simulate,
)
from vibro_colonoscope.regime_map import (
    DriftingCourse,
    classify_regime,
    sweep_regime_map,
)


def test_classify_regime_covers_all_four_states() -> None:
    assert classify_regime(-12.0, False) == "backward_slip"
    assert classify_regime(0.3, False) == "stalled"
    assert classify_regime(18.0, False) == "periodic_forward"
    assert classify_regime(65.0, True) == "high_speed_stick_slip"


def test_regime_sweep_identifies_backward_stall_and_forward_regimes() -> None:
    config = SimulationConfig(duration_s=1.2, sample_rate_hz=600.0, discard_s=0.4)
    rows = sweep_regime_map(
        frequencies_hz=np.array([18.0, 32.0]),
        asymmetry_ratios=np.array([0.7, 1.0, 1.8]),
        force_amplitude_n=0.25,
        config=config,
    )
    by_key = {(row["frequency_hz"], row["asymmetry_ratio"]): row for row in rows}
    assert by_key[(32.0, 0.7)]["regime"] == "backward_slip"
    assert by_key[(32.0, 1.0)]["regime"] == "stalled"
    assert by_key[(32.0, 1.8)]["regime"] == "periodic_forward"
    assert by_key[(18.0, 1.8)]["regime"] == "high_speed_stick_slip"
    for row in rows:
        assert float(row["peak_wall_force_n"]) > 0.0
        assert np.isfinite(float(row["stroke_efficiency"]))


def test_adaptive_tracker_backs_off_when_stroke_exceeds_safety_ratio() -> None:
    policy = AdaptiveExcitation(
        initial_frequency_hz=30.0,
        min_frequency_hz=24.0,
        max_frequency_hz=45.0,
        step_hz=2.0,
        stroke_safety_ratio=0.90,
    )
    tracker = policy.make_tracker()
    next_freq = tracker.update(
        dt_s=0.25,
        displacement_m=0.008,
        peak_stroke_m=0.0038,
        stroke_limit_m=0.004,
    )
    assert next_freq > 30.0
    assert policy.min_frequency_hz <= next_freq <= policy.max_frequency_hz


def test_adaptive_excitation_stays_bounded_and_beats_detuned_fixed_under_drift() -> None:
    device = Device()
    friction = Friction()
    config = SimulationConfig(duration_s=3.5, sample_rate_hz=600.0, discard_s=0.0)
    course = DriftingCourse(base_course=Course())

    fixed = FixedExcitation(force_amplitude_n=0.40, frequency_hz=40.0)
    adaptive = AdaptiveExcitation(
        force_amplitude_n=0.40,
        initial_frequency_hz=40.0,
        min_frequency_hz=26.0,
        max_frequency_hz=48.0,
        step_hz=2.0,
        update_interval_s=0.25,
    )

    fixed_res = simulate(device, friction, config=config, course=course, policy=fixed)
    adaptive_res = simulate(device, friction, config=config, course=course, policy=adaptive)

    assert adaptive_res.commanded_frequency_hz is not None
    assert float(np.min(adaptive_res.commanded_frequency_hz)) >= adaptive.min_frequency_hz
    assert float(np.max(adaptive_res.commanded_frequency_hz)) <= adaptive.max_frequency_hz
    assert np.allclose(adaptive_res.commanded_amplitude_n, adaptive.force_amplitude_n)
    assert float(np.max(np.abs(adaptive_res.relative_position_m))) <= device.stroke_limit_m
    assert float(adaptive_res.body_position_m[-1]) > float(fixed_res.body_position_m[-1]) * 1.3
