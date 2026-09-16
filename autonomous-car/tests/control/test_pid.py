import pytest

from autonomous_car.control import PIDController


def test_pid_proportional_output() -> None:
    pid = PIDController(kp=0.5, ki=0.0, kd=0.0)
    assert pid.update(target=4.0, measured=2.0, dt=0.1) == pytest.approx(1.0)


def test_pid_clamps_output() -> None:
    pid = PIDController(kp=10.0, ki=0.0, kd=0.0)
    assert pid.update(target=10.0, measured=0.0, dt=0.1) == 1.0


def test_pid_rejects_invalid_dt() -> None:
    pid = PIDController(kp=1.0, ki=0.0, kd=0.0)
    with pytest.raises(ValueError):
        pid.update(target=1.0, measured=0.0, dt=0.0)
