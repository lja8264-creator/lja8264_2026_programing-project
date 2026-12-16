import importlib.util
from pathlib import Path
from types import SimpleNamespace
import copy
import pytest
from parking_rl import direct_session


def test_one_actor_is_reused_through_live_preflight(tmp_path,monkeypatch):
    actor=object();closed=[];calls=[]
    def prepare(*args,**kwargs):
        assert kwargs==dict(online=True,keep_actor=True)
        return {},actor
    def controller(report,trajectory,actor=None):
        calls.append(actor)
        return SimpleNamespace(close=lambda:closed.append(True))
    def run(*args,**kwargs):
        assert kwargs['control'] is control[0]
        assert kwargs['active'] is False
        return dict(result='time_limit',command_transmission=False)
    control=[]
    def factory(*args,**kwargs):
        c=controller(*args,**kwargs);control.append(c);return c
    monkeypatch.setattr(direct_session,'prepare',prepare)
    monkeypatch.setattr(direct_session,'DirectTrialController',factory)
    monkeypatch.setattr(direct_session,'run',run)
    result=direct_session.session('c','b','s','target',tmp_path/'session',seconds=1.)
    assert calls==[actor] and closed==[True] and result['actor_loads']==1
    assert result['command_transmission'] is False


def test_capture_ends_only_on_fresh_synchronized_required_inputs():
    pytest.importorskip('rclpy')
    spec=importlib.util.spec_from_file_location('parking_capture',Path('rear_parking/tools/capture_rviz_parking.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    counts={'/vehicle/state':2,'/vehicle/parking_telemetry':2}
    samples={'/parking/paint_map':[{}],'/vehicle/state':dict(status=1,map_id=1,frame='mgeo_local',speed_mps=0.,stamp=10.),
             '/vehicle/parking_telemetry':dict(map_id=1,frame_id='mgeo_local',packet_length=245,gear=1,stamp_sec=10.),
             '/safety/current_obstacles':dict(valid=True,stamp=10.)}
    assert module.inputs_ready(samples,counts,10.05,True)
    assert not module.inputs_ready(samples,counts,10.3,True)
    stale=copy.deepcopy(samples);stale['/safety/current_obstacles']['valid']=False
    assert not module.inputs_ready(stale,counts,10.05,True)
    moving=copy.deepcopy(samples);moving['/vehicle/state']['speed_mps']=.1
    assert not module.inputs_ready(moving,counts,10.05,True)
    missing=copy.deepcopy(samples);missing.pop('/parking/paint_map')
    assert not module.inputs_ready(missing,counts,10.05,True)
    assert not module.inputs_ready(samples,{},10.05,True)


@pytest.mark.parametrize('path',[
    'rear_parking/configs/ppo_map_catalog_v4/config.yaml',
    'rear_parking/configs/ppo_map_catalog_v4/warm_start/config.yaml',
])
def test_fast_safe_yaml_preserves_full_configuration(path):
    import yaml
    from parking_rl.env import load_config
    assert load_config(path)==yaml.safe_load(Path(path).read_text())
