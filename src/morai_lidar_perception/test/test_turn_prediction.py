import math
from collections import deque
import numpy as np
from morai_lidar_perception.target_motion import transition,forecast,prediction_scale,suppress_duplicate_ghosts,update_turn
from morai_lidar_perception.obstacle_tracking import ObstacleTracker


def track(rate=0.,hint=False):
    return dict(id=1,kf=np.array([10.,0.,5.,0.]),last_observed_kf=np.array([10.,0.,5.,0.]),
                center=np.array([10.,0.,1.]),velocity=np.array([5.,0.,0.]),cov=np.eye(4)*.2,
                yaw=0.,size=np.array([4.,2.,1.5]),hits=10,last_seen=1.,filter_time=1.,
                motion_verified=True,turn_rate=rate,turn_confidence=.9 if rate else 0.,turn_hint=hint,structure=False,pillar=False)


def test_turn_transition_has_curvature_and_straight_limit():
    t=track(.5,True)
    position=(transition(1.,.5)@t['kf'])[:2]
    assert position[1]>1. and position[0]<15.
    assert np.allclose(transition(.2,0)@t['kf'],transition(.2,1e-8)@t['kf'])
    right=(transition(1.,-.5)@t['kf'])[:2]
    assert right[1]<-1.


def test_turn_coasting_is_nonzero_but_shorter_and_read_only():
    tr=ObstacleTracker(min_hits=1,max_age=.9);t=track(.5,True);tr.tracks={1:t}
    before=t['kf'].copy();p=tr.preview(1.3)[0]
    assert p['center'][0]>10. and p['center'][1]>0
    assert np.linalg.norm(p['center'][:2]-t['center'][:2])<5*.25
    assert np.array_equal(before,t['kf'])
    assert not tr.preview(1.7)  # Turn ghosts expire earlier; internal ID remains.
    assert 1 in tr.tracks


def test_forecast_line_starts_at_box_and_turn_horizon_is_reduced():
    straight=forecast(track(),origin=np.array([20.,3.,1.]))
    curved=forecast(track(.5,True),origin=np.array([20.,3.,1.]))
    assert np.allclose(curved[0],[20.,3.,1.])
    assert curved[-1,1]>3 and curved[-1,0]>20
    assert np.linalg.norm(curved[-1]-curved[0])<np.linalg.norm(straight[-1]-straight[0])
    assert 0<prediction_scale(track(.5,True))<1
    stopped=track();stopped['kf'][2:]=0.;stopped['velocity'][:]=0
    assert not len(forecast(stopped))


def test_near_identical_old_ghost_hidden_but_neighbor_retained():
    fresh=track();fresh.update(coasting=False,observation_age=0.)
    old=track();old.update(id=2,coasting=True,observation_age=.2)
    neighbor=track();neighbor.update(id=3,coasting=True,observation_age=.2,center=np.array([10.,3.,1.]))
    shown=suppress_duplicate_ghosts([fresh,old,neighbor])
    assert {t['id'] for t in shown}=={1,3}
    assert old['shadow_suppressed']


def test_motion_turn_estimate_ignores_a_single_flip_and_learns_sustained_turn():
    t=track();t['previous_course']=0.
    item=dict(yaw=0.,size=np.array([4.,2.,1.5]),support_points=None)
    for i in range(1,12):
        course=i*.04;t['kf'][2:]=5*np.array([math.cos(course),math.sin(course)])
        update_turn(t,item,.1)
    assert t['turn_confidence']>=.5 and .2<t['turn_rate']<.6
    t['kf'][2:]=0.;update_turn(t,item,.1)
    assert not t['turn_hint']


def test_prediction_marker_is_a_line_and_is_retired_with_track():
    from morai_lidar_perception.map_obstacle_view import MapObstacleView
    from visualization_msgs.msg import Marker
    from builtin_interfaces.msg import Time
    class Capture:
        def publish(self,msg):self.msg=msg
    v=MapObstacleView.__new__(MapObstacleView);v.frame='mgeo_local';v.labels=False;v.previous_keys=set();v.retired={};v.boxes_pub=Capture();v.show_predictions=True
    v.publish_tracks([track(.4,True)],Time())
    lines=[m for m in v.boxes_pub.msg.markers if m.type==Marker.LINE_STRIP and m.action==Marker.ADD]
    assert len(lines)==1 and lines[0].ns=='obstacle_predictions' and len(lines[0].points)>2
    assert lines[0].points[-1].y>lines[0].points[0].y
    ident=lines[0].id;v.publish_tracks([],Time())
    assert any(m.id==ident and m.ns=='obstacle_predictions' and m.action==Marker.DELETE for m in v.boxes_pub.msg.markers)


def test_prediction_requires_observed_motion_not_filter_velocity_alone():
    t=track();t['motion_verified']=False
    assert not len(forecast(t))


def test_changing_crop_on_static_wall_does_not_verify_motion():
    from morai_lidar_perception.target_motion import update_motion_evidence
    t=track();t['motion_verified']=False;t['kf'][2:]=[2.,0.]
    def wall(offset):
        x=np.linspace(offset,offset+4,81)
        return np.array([[float(a),y,z] for a in x for y in (-1.,1.) for z in (.2,2.)])
    t['support_points']=wall(0)
    for i in range(1,15):
        points=wall(i*.2)
        item=dict(center=np.mean(points,axis=0),yaw=0.,size=np.array([4.,2.,1.8]),support_points=points,structure=False)
        update_motion_evidence(t,item,.1,1+i*.1);t['support_points']=points
    assert t['short_static_support_residual']<.02
    assert not t['motion_verified'] and not len(forecast(t))


def test_coherent_translation_of_real_support_verifies_moving_object():
    from morai_lidar_perception.target_motion import update_motion_evidence
    t=track();t['motion_verified']=False;t['kf'][2:]=[2.,0.]
    initial=np.array([[a,b,z] for a in (-2.,2.) for b in (-1.,1.) for z in (.2,1.7)])
    t['support_points']=initial
    for i in range(1,12):
        points=initial+np.array([i*.2,0.,0.])
        item=dict(center=np.mean(points,axis=0),yaw=0.,size=np.array([4.,2.,1.5]),support_points=points,structure=False)
        update_motion_evidence(t,item,.1,1+i*.1);t['support_points']=points
    assert t['motion_verified'] and len(forecast(t))>2
    assert t['moving_support_residual']<.01
