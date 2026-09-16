from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class SpeedPlanner:
    cruise_speed_mps: float = 5.0
    stop_distance_m: float = 5.0

    def target_speed(self, nearest_obstacle_m: float | None) -> float:
        if nearest_obstacle_m is None:
            return self.cruise_speed_mps
        if nearest_obstacle_m <= self.stop_distance_m:
            return 0.0
        return self.cruise_speed_mps
