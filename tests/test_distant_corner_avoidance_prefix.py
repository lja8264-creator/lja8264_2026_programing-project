"""Replay the blocked MORAI approach; no ROS or vehicle commands."""
import json
from pathlib import Path

import numpy as np
import pytest

from morai_navigation.lattice_inspection import InspectionConfig, inspect_candidates
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.local_route_core import LocalRouteSelector
from morai_navigation.maneuver_connector import ManeuverSettings


@pytest.fixture
def scene():
    root=Path(__file__).resolve().parents[1]
    data=json.loads((root/'tests/fixtures/close_obstacle_distant_corner.json').read_text())
    ref=np.array(data['reference']);pose=np.array(data['pose'])
    objects=data['objects']
    for obj in objects:
        for key in ('center','size','polygon','velocity'):
            if key in obj:obj[key]=np.array(obj[key])
    road=LatticeRoad(json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text()),data['links'])
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,cruise_mps=50/3.6,
        minimum_horizon_m=35.,maximum_horizon_m=100.,horizon_time_s=8.)
    core=LocalRouteSelector(ref,road,cfg,smooth_avoidance_enabled=True,
        early_avoidance_search_enabled=True,cruise_lane_change_enabled=True,
        avoidance_distance_enabled=True,fixed_cruise_speed=True,
        maneuver_settings=ManeuverSettings(enabled=False))
    return core,pose,objects


def update(core,pose,objects):
    result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    return core.update(result,pose,objects,1.,1)


def test_distant_steering_failure_no_longer_vetoes_valid_near_pass(scene,monkeypatch):
    core,pose,objects=scene
    with monkeypatch.context() as context:
        context.setattr(core,'checked_avoidance_prefix',lambda *args:None)
        before=update(core,pose,objects)
    assert before['path'] is None and 'STEERING_LIMIT' in before['reason']
    after=update(core,pose,objects)
    path=after['path']
    assert after['state']=='FOLLOW_LOCAL' and after['speed_mps']>0.
    assert path['finite_avoidance_prefix'] and path['window_limited']
    assert path['close_obstacle_transition'] and path['tracking_buffer_m']==.75
    assert core.validate(path,pose,objects)==(True,'VALIDATED')
    assert np.linalg.norm(np.diff(path['xy'],axis=0),axis=1).sum()<40.
    assert after['speed_mps']<=core.finite_prefix_speed(path,pose,core.cfg.cruise_mps)


def test_new_obstacle_on_prefix_still_revokes_execution(scene):
    core,pose,objects=scene
    path=update(core,pose,objects)['path']
    assert path is not None
    obstacle=dict(id=999,center=np.r_[path['xy'][35],1.],size=np.array([4.,4.,2.]),yaw=float(path['yaw'][35]))
    assert core.validate(path,pose,objects+[obstacle])==(False,'FULL_BODY_COLLISION')


def test_near_entry_steering_failure_is_not_hidden_by_trimming(scene):
    core,pose,objects=scene
    xy=pose[:2]+np.c_[np.arange(0.,40.,.25),np.zeros(160)]
    yaw=np.zeros(len(xy));yaw[1:]=1.
    path=dict(xy=xy,yaw=yaw,offset=-2.6,transition_m=16.,end_station=40.)
    assert core.checked_avoidance_prefix(path,pose,objects,0.) is None
