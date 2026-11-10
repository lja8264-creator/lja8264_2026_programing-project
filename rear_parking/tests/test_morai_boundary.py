"""Regression for a real nominal path that left too little tracking clearance."""
import json
from pathlib import Path
import pytest
from parking_rl.env import ParkingEnv
from parking_rl.parallel_planner import ParallelPlanner
from parking_rl.morai_current_start import validate_cached_plan

ROOT=Path('rear_parking/reports/rviz_parking_3xKNcW/selector/click_3398191131284')


def test_real_tight_path_is_rejected_with_tracking_reserve_without_enlarging_map():
    selection=json.loads((ROOT/'selection/selection.json').read_text())
    report=Path(selection['report']);record=json.loads(Path(selection['trajectory']).read_text())
    plan=json.loads(report.with_name('plan.json').read_text());env=ParkingEnv(record['config'])
    try:
        obs,_=env.reset(seed=record['seed'],options=record['options'])
        original_region=env.drivable.region.wkb
        validate_cached_plan(plan,env,ParallelPlanner(env,paint_mode='penalize'),obs)
        with pytest.raises(ValueError,match='static collision'):
            validate_cached_plan(plan,env,ParallelPlanner(env,paint_mode='penalize',margin=.2),obs)
        assert env.drivable.region.wkb==original_region
        assert env.drivable.margin==.02
    finally:env.close()
