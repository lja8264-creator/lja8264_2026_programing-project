from dataclasses import dataclass

from autonomous_car.domain import ControlCommand


@dataclass(slots=True)
class LowSpeedController:
    """Straight-line controller with conservative output limits."""

    target_speed_mps: float = 1.0
    throttle_limit: float = 0.15
    brake_gain: float = 0.35
    throttle_gain: float = 0.12

    def command(self, speed_mps: float) -> ControlCommand:
        error = self.target_speed_mps - max(0.0, speed_mps)
        if error >= 0.0:
            return ControlCommand(
                throttle=min(self.throttle_limit, self.throttle_gain * error),
                brake=0.0,
                steering_rad=0.0,
            )
        return ControlCommand(
            throttle=0.0,
            brake=min(1.0, self.brake_gain * -error),
            steering_rad=0.0,
        )

    @staticmethod
    def stop() -> ControlCommand:
        return ControlCommand(throttle=0.0, brake=1.0, steering_rad=0.0)
