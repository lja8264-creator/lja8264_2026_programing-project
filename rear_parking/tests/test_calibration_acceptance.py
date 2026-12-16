import json
from pathlib import Path
import pytest
from parking_rl.calibration import compare
from parking_rl.acceptance import assess
from parking_rl.model import State,Actuator,integrate


def test_calibration_compare_synthetic_units(config,tmp_path):
    state=State();actuator=Actuator(config['vehicle']);rows=[]
    for i in range(31):
        rows.append(dict(time=i*.1,**state.to_dict(),target_steer=.2,target_speed=1.))
        for _ in range(10):
            speed,steer=actuator.update(state,.2,1.,.01);integrate(state,speed,steer,.01,config['vehicle']['wheelbase'])
    record=tmp_path/'sample.json';record.write_text(json.dumps(dict(reference='rear_axle',signed_speed_verified=True,rows=rows)))
    result=compare(config,record,tmp_path/'result.json')
    assert max(result['original_rmse'])<1e-4
    with pytest.raises(ValueError):compare(config,record,tmp_path/'fit.json',True)


def test_acceptance_gate_requires_each_stage_and_enough_attempts(tmp_path):
    report=tmp_path/'report.json';report.write_text('{}')
    result=assess(report,Path(__file__).parents[1]/'configs/acceptance.yaml',tmp_path/'gate.json')
    assert result['passed'] is False and result['reasons']


def test_fit_keeps_confirmed_geometry_and_uses_measured_steering(config,tmp_path):
    import math
    pytest.importorskip('scipy')
    state=State();actuator=Actuator(config['vehicle']);rows=[]
    for i in range(51):
        angle=.3*math.sin(i*.2);target=1. if i<25 else 0.
        rows.append(dict(time=i*.1,**state.to_dict(),target_steer=angle,target_speed=target))
        for _ in range(10):
            speed,steer=actuator.update(state,angle,target,.01);integrate(state,speed,steer,.01,config['vehicle']['wheelbase'])
    record=tmp_path/'fit_sample.json';record.write_text(json.dumps(dict(reference='rear_axle',signed_speed_verified=True,rows=rows)))
    result=compare(config,record,tmp_path/'result.json',fit=True)
    assert result['geometry_fixed'] and not result['applied_to_training']
    for key in ['wheelbase','front','rear','width']:assert result['candidate_vehicle'][key]==config['vehicle'][key]
    assert result['measured_steering_rmse'] is not None and 'wheelbase' not in result['fitted_parameters']
