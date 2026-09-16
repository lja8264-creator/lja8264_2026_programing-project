from dataclasses import dataclass


@dataclass(slots=True)
class PIDController:
    kp: float
    ki: float
    kd: float
    output_min: float = -1.0
    output_max: float = 1.0
    integral: float = 0.0
    previous_error: float | None = None

    def update(self, target: float, measured: float, dt: float) -> float:
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        error = target - measured
        self.integral += error * dt
        derivative = 0.0 if self.previous_error is None else (error - self.previous_error) / dt
        self.previous_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return min(self.output_max, max(self.output_min, output))

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = None
