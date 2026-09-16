import pytest

from autonomous_car.domain import ControlCommand, EgoState, Point2D


def test_planar_speed() -> None:
    state = EgoState(Point2D(0.0, 0.0), 3.0, 4.0, 0.0, 0.0)
    assert state.speed_mps == 5.0


def test_control_input_range() -> None:
    with pytest.raises(ValueError):
        ControlCommand(throttle=1.1)
