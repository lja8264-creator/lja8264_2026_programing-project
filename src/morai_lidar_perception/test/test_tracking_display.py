"""Jitter, identities, wall corners and low-surface masking regressions."""
import json
import math

import numpy as np
import pytest
from morai_lidar_perception.obstacle_tracking import ObstacleTracker
from morai_lidar_perception.structure_outline import wall_segments
from morai_lidar_perception.road_mask import RoadMask
from morai_lidar_perception.detection_core import Config,detect


def measurement(x=10.,y=0.,yaw=0.,size=(4.,2.,1.5)):
    return {'center':np.array([x,y,1.]),'size':np.array(size,float),'yaw':yaw,
            'support_points':None,'structure':False}


def test_jitter_reduced_and_identity_preserved():
    rng=np.random.default_rng(44);tracker=ObstacleTracker()
    raw=[];filtered=[];ids=[]
    for i in range(100):
        x=10.+rng.normal(0,.2)
        visible=tracker.update([measurement(x=x,yaw=rng.normal(0,.07))],i*.1)
        raw.append(x)
        if visible:filtered.append(visible[0]['center'][0]);ids.append(visible[0]['id'])
    assert len(set(ids))==1
    assert np.std(filtered[20:])<np.std(raw[21:])*.8


def test_repeated_scan_cannot_confirm_a_track():
    tracker=ObstacleTracker(min_hits=2)
    assert not tracker.update([measurement()],1.)
    assert not tracker.update([measurement()],1.)
    assert len(tracker.update([measurement()],1.1))==1
    assert not tracker.update([],1.5)


def test_axis_wrap_and_square_orientation():
    tracker=ObstacleTracker(min_hits=1)
    tracker.update([measurement(yaw=math.radians(89))],0.)
    t=tracker.update([measurement(yaw=math.radians(-89))],.1)[0]
    assert abs(abs(math.degrees(t['yaw']))-90)<2
    tracker=ObstacleTracker(min_hits=1)
    tracker.update([measurement(yaw=.1,size=(2.,2.,1.))],0.)
    t=tracker.update([measurement(yaw=1.5,size=(2.,2.,1.))],.1)[0]
    assert t['yaw']==pytest.approx(.1)


def test_two_walls_keep_the_corner_not_one_diagonal_box():
    rng=np.random.default_rng(2)
    x=np.linspace(0,6,70);z=rng.uniform(.1,2.,70)
    points=np.vstack([np.column_stack([x,rng.normal(0,.02,70),z]),
                      np.column_stack([rng.normal(0,.02,70),x,z])])
    lines=wall_segments(points)
    assert len(lines)>=2
    directions=[]
    for a,b,_,_ in lines:
        v=b-a;directions.append(abs(math.degrees(math.atan2(v[1],v[0])))%180)
    assert any(min(a,180-a)<3 for a in directions)
    assert any(abs(a-90)<3 for a in directions)


def test_low_surface_mask_retains_road_obstacles(tmp_path):
    rows=[{'idx':'road','points':[[float(x),0.,0.] for x in range(31)],'width_start':3.5}]
    (tmp_path/'link_set.json').write_text(json.dumps(rows));mask=RoadMask(tmp_path)
    assert mask.intersects(np.array([[10.,0.,.2],[11.,1.,.2]]))
    assert not mask.intersects(np.array([[10.,4.,.2],[11.,5.,.2]]))
    # A cluster touching the road must not be hidden as sidewalk.
    assert mask.intersects(np.array([[10.,4.,.2],[10.,1.5,.2]]))


def test_low_flat_surface_is_only_a_candidate_not_removed():
    x,y=np.meshgrid(np.linspace(4,30,75),np.linspace(-8,8,50))
    road=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    x,y=np.meshgrid(np.linspace(10,16,35),np.linspace(4,6,15))
    pavement=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.25)])
    result=detect(np.vstack([road,pavement]),Config())
    assert result.valid and result.objects
    assert any(obj['low_surface_candidate'] for obj in result.objects)


def test_isolated_large_angle_flip_is_ignored():
    tracker=ObstacleTracker(min_hits=1)
    tracker.update([measurement(yaw=0.)],0.)
    track=tracker.update([measurement(yaw=math.radians(89))],.1)[0]
    assert track['yaw']==pytest.approx(0.)
