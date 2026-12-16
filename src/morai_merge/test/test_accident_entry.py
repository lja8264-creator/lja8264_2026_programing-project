import json,math
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest
from morai_merge.accident_entry import _fit,entry_speed_limit,entry_curvature_limit
from morai_merge.accident_lane import adjacent_line
from morai_merge.map_sections import MergeMap
from morai_merge.geometry import Line
from morai_merge.merge_motion import MergeMotionValidator
from morai_navigation.lattice_inspection import InspectionConfig
from morai_navigation.local_route_core import LocalRouteSelector
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.lattice_core import vehicle_samples
from morai_navigation.follower_core import Follower,local_pursuit_limits
from morai_common.collision import collision_mask


@pytest.fixture(scope='module',params=['close_accident_entry.json','retry_accident_entry.json','traffic_accident_entry.json'])
def fitted(request):
    root=Path(__file__).resolve().parents[3]
    scene=json.loads((Path(__file__).parent/'fixtures'/request.param).read_text())
    rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    line=Line(scene['points']);pose=np.array(scene['pose']);cfg=InspectionConfig(margin=.1)
    road=LatticeRoad(rows,scene['ids'],True,cache_static_geometry=True)
    objects=scene['objects']
    for o in objects:
        for k in ('center','size','polygon','velocity'):o[k]=np.asarray(o[k])
    base=LocalRouteSelector(line.points[:,:2],road,cfg)
    at=line.project(pose[:2]).station
    _,target=adjacent_line(MergeMap(rows),scene['ids'],road,line.at(at+7.),line.heading(at+7.))
    path=_fit(target,pose,line.points[:,:2],road,cfg,objects)
    assert path is not None
    return path,pose,objects,base


def test_close_entry_passes_full_body_and_map_at_low_speed_only(fitted):
    path,pose,objects,base=fitted
    assert base.validate(path,pose,objects)==(False,'STEERING_LIMIT')
    motion=MergeMotionValidator(base);motion.enabled=True;motion.accident_endpoint=path['accident_endpoint']
    motion.target_mps=entry_speed_limit(path,base.cfg,20/3.6)
    assert 0<motion.target_mps<=2.
    assert motion.validate(path,pose,objects)[0]
    motion.target_mps=6.
    assert not motion.validate(path,pose,objects)[0]
    motion.target_mps=2.
    fast=pose.copy();fast[3]=10.
    assert not motion.validate(path,fast,objects)[0]
    motion.accident_endpoint=None
    assert not motion.validate(path,pose,objects)[0]


def test_new_collision_is_not_overridden_by_a_fitted_curve(fitted):
    path,pose,objects,base=fitted
    extra=dict(objects[0]);extra.update(id=999,center=np.r_[path['xy'][10],0.],
        polygon=path['xy'][10]+np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]]),
        size=np.array([2.,2.,1.]),velocity=np.zeros(2),velocity_uncertainty=0.,turn_rate=0.,extra_padding=0.)
    motion=MergeMotionValidator(base);motion.enabled=True;motion.accident_endpoint=path['accident_endpoint'];motion.target_mps=2.
    assert not motion.validate(path,pose,[*objects,extra])[0]


@pytest.mark.parametrize('speed',[1.,2.])
def test_actual_pure_pursuit_rollout_stays_clear_and_on_road(fitted,speed):
    path,initial,objects,base=fitted;pose=initial.copy();dt=.04
    preview,minimum=local_pursuit_limits('ACCIDENT_LANE_CHANGE',speed,.5,1.5)
    follower=Follower(np.c_[path['xy'],np.zeros(len(path['xy'])),np.ones(len(path['xy']))],60,2.7,36.25,
        sign=1,curvature_lookahead=True,turn_preview_angle=preview,minimum_lookahead=minimum,
        lookahead_base_m=2.,lookahead_time_s=.55,minimum_lookahead_time_s=.6,steering_rate_per_second=2.,terminal=False)
    for _ in range(1000):
        _,steer,stop=follower.command(pose,1,dt)
        wanted=0. if stop or follower.reason=='ALIGN_STEERING' else speed
        pose[3]+=np.clip(wanted-pose[3],-2*dt,dt)
        pose[:2]+=pose[3]*dt*np.array([math.cos(pose[2]),math.sin(pose[2])])
        pose[2]+=pose[3]*dt*math.tan(steer*math.radians(36.25))/2.7
        assert not collision_mask(pose[None,:2],pose[None,2],objects,base.cfg).any()
        assert base.road.contains(vehicle_samples(pose[None,:2],pose[None,2],base.cfg,0.),pose[None,2])
        if follower.progress>30.:break
    assert follower.progress>30.


def test_normal_and_fast_pursuit_settings_are_unchanged():
    assert local_pursuit_limits('FOLLOW_LOCAL',1.,.5,1.5)==(.5,1.5)
    assert local_pursuit_limits('ACCIDENT_LANE_CHANGE',6.,.5,1.5)==(.5,1.5)


def test_route_reset_discards_a_pending_geometry_result(fitted):
    from concurrent.futures import Future
    from types import SimpleNamespace
    from morai_merge.accident_entry import AccidentEntryJob
    path,pose,objects,base=fitted
    submitted=[]
    def submit(*args):
        future=Future();submitted.append((future,args));return future
    job=AccidentEntryJob(SimpleNamespace(submit=submit),[],['test'])
    assert job.poll(Line(path['xy']),pose,base,objects) is None
    assert job.audit['state']=='FITTING' and job.future is submitted[0][0]
    job.reset()
    assert submitted[0][0].cancelled() and job.future is None
    assert job.audit['state']=='IDLE'


def test_fitted_old_start_cannot_execute_after_reposition(fitted):
    path,pose,objects,base=fitted
    changed=pose.copy();changed[0]-=2.
    motion=MergeMotionValidator(base);motion.enabled=True;motion.accident_endpoint=path['accident_endpoint'];motion.target_mps=2.
    assert motion.validate(path,changed,objects)==(False,'ENTRY_MISMATCH')
