import pytest

from autonomous_car.control.safety import LowSpeedController


def test_accelerates_gently_below_target() -> None:
    command = LowSpeedController(target_speed_mps=1.0).command(0.0)
    assert command.throttle == pytest.approx(0.12)
    assert command.brake == 0.0
    assert command.steering_rad == 0.0


def test_throttle_is_limited() -> None:
    command = LowSpeedController(target_speed_mps=2.0).command(0.0)
    assert command.throttle == 0.15


def test_brakes_above_target() -> None:
    command = LowSpeedController(target_speed_mps=1.0).command(2.0)
    assert command.throttle == 0.0
    assert command.brake == pytest.approx(0.35)


def test_stop_uses_full_brake_and_zero_throttle() -> None:
    command = LowSpeedController.stop()
    assert command.throttle == 0.0
    assert command.brake == 1.0
    assert command.steering_rad == 0.0
