import pytest

from vibro_colonoscope.model import Device, Friction, friction_force


def test_friction_opposes_motion_and_is_directional() -> None:
    parameters = Friction()
    forward = friction_force(0.01, parameters)
    backward = friction_force(-0.01, parameters)
    assert forward > 0.0
    assert backward < 0.0
    assert abs(backward) > forward


def test_invalid_mass_is_rejected() -> None:
    with pytest.raises(ValueError, match="positive"):
        Device(body_mass_kg=0.0).validate()
