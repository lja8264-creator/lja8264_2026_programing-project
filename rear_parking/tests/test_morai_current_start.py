import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import load_config
from parking_rl.morai_current_start import snapshot_start,validate_cached_plan
from parking_rl.env import ParkingEnv
from parking_rl.parallel_planner import ParallelPlanner

ROOT=Path(__file__).resolve().parents[1]


def inputs():
    return (json.loads((ROOT/'reports/morai_commissioning_v1/current_start_snapshot_001.json').read_text()),
            load_config(ROOT/'reports/morai_commissioning_v1/candidate_connection.yaml'))


def test_current_start_preserves_reported_p_gear_as_evidence_and_transforms_pose():
    snapshot,c=inputs();state,evidence=snapshot_start(snapshot,c)
    assert evidence['reported_wire_gear']==1 and state['gear']==1
    assert 'no real initialization' in evidence['planned_initialization']
    np.testing.assert_allclose([state['x'],state['y'],state['yaw']],[-32.0085,2.18286,1.23477],atol=.001)


@pytest.mark.parametrize('change',['moving','stale','nan_speed','wrong_frame','skew','nan_steer'])
def test_invalid_snapshot_is_not_used_to_generate_vehicle_path(change):
    snapshot,c=inputs();s=snapshot['topics']['/vehicle/state'];t=snapshot['topics']['/vehicle/parking_telemetry']
    if change=='moving':s['speed_mps']=.5
    elif change=='stale':s['age_s']=1.
    elif change=='nan_speed':s['speed_mps']=float('nan')
    elif change=='wrong_frame':s['frame']='other'
    elif change=='skew':t['stamp_sec']=s['stamp']-1.
    elif change=='nan_steer':t['front_steer_angle_deg_raw']=float('nan')
    with pytest.raises(ValueError):snapshot_start(snapshot,c)


def test_current_pose_path_is_not_reused_after_initial_pose_or_geometry_changes():
    snapshot,c=inputs();state,_=snapshot_start(snapshot,c)
    plan=json.loads((ROOT/'reports/morai_commissioning_v1/current_start_probe_002/plan.json').read_text())
    env=ParkingEnv(c)
    try:
        obs,_=env.reset(seed=990001,options=dict(stage=3,bay_index=9,state=state,start_kind='explicit'))
        planner=ParallelPlanner(env,paint_mode='penalize');validate_cached_plan(plan,env,planner,obs)
        moved=copy.deepcopy(plan);moved['initial'][0]+=.1
        with pytest.raises(ValueError,match='initial pose'):validate_cached_plan(moved,env,planner,obs)
        discontinuous=copy.deepcopy(plan);discontinuous['segments'][-1]['pose'][0]+=.2
        with pytest.raises(ValueError,match='continuity'):validate_cached_plan(discontinuous,env,planner,obs)
    finally:env.close()
