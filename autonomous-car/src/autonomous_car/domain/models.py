from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Point2D:
    x: float
    y: float


@dataclass(frozen=True, slots=True)
class EgoState:
    """Vehicle state in map frame; SI units except heading_deg."""

    position: Point2D
    velocity_x_mps: float
    velocity_y_mps: float
    heading_deg: float
    steering_rad: float

    @property
    def speed_mps(self) -> float:
        return (self.velocity_x_mps**2 + self.velocity_y_mps**2) ** 0.5


@dataclass(frozen=True, slots=True)
class ControlCommand:
    throttle: float = 0.0
    brake: float = 0.0
    steering_rad: float = 0.0

    def __post_init__(self) -> None:
        if not 0.0 <= self.throttle <= 1.0:
            raise ValueError("throttle must be between 0 and 1")
        if not 0.0 <= self.brake <= 1.0:
            raise ValueError("brake must be between 0 and 1")
