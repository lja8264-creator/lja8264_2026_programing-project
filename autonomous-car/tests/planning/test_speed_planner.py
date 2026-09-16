from autonomous_car.planning import SpeedPlanner


def test_cruises_with_clear_path() -> None:
    assert SpeedPlanner(cruise_speed_mps=6.0).target_speed(None) == 6.0


def test_stops_for_close_obstacle() -> None:
    planner = SpeedPlanner(cruise_speed_mps=6.0, stop_distance_m=5.0)
    assert planner.target_speed(4.9) == 0.0
