import math
import numpy as np
from morai_lidar_perception.obstacle_tracking import ObstacleTracker,axis_difference
from morai_lidar_perception.detection_core import oriented_box


def car(x,y=0.,yaw=0.,partial=False):
    p=np.array([[a,b,z] for a in ((2.,) if partial else (-2.,2.)) for b in (-1.,1.) for z in (.2,1.7)])
    c,s=math.cos(yaw),math.sin(yaw)
    p[:,:2]=p[:,:2]@np.array([[c,s],[-s,c]])+[x,y]
    center,size,q=oriented_box(p)
    return dict(center=center,size=size,yaw=2*math.atan2(q[2],q[3]),support_points=p,structure=False)


def test_moving_car_partial_face_keeps_size_center_and_id():
    tr=ObstacleTracker(min_hits=1,max_age=.6)
    ids=[];errors=[]
    for i in range(60):
        x=10.+.2*i
        t=tr.update([car(x,partial=i>=15)],i*.1)[0]
        ids.append(t['id']);errors.append(abs(t['center'][0]-x))
        if i>=15:
            assert np.allclose(t['size'],[4,2,1.5],atol=.12)
            assert abs(axis_difference(t['yaw'],0))<.05
    assert len(set(ids))==1
    assert max(errors[15:])<.3
    assert abs(t['velocity'][0]-2)<.3


def test_moving_car_is_predicted_during_short_occlusion():
    tr=ObstacleTracker(min_hits=1,max_age=.6)
    for i in range(20):t=tr.update([car(10.+.3*i)],i*.1)[0]
    ident=t['id'];last=t['center'].copy()
    t=tr.update([],2.2)[0]
    assert t['coasting'] and t['center'][0]>last[0]+.6
    t=tr.update([car(10.+.3*24)],2.4)[0]
    assert t['id']==ident and tr.created==1


def test_reverse_motion_does_not_flip_body_axis():
    tr=ObstacleTracker(min_hits=1)
    for i in range(50):t=tr.update([car(25.-.2*i)],i*.1)[0]
    assert abs(axis_difference(t['yaw'],0))<.03
    assert t['velocity'][0]<-1.8
    assert t['heading_source']=='shape+trajectory'


def test_real_gradual_turn_changes_heading_without_size_breathing():
    tr=ObstacleTracker(min_hits=1);x=10.;y=0.;ids=[]
    for i in range(80):
        yaw=min(i*.01,.65);x+=.2*math.cos(yaw);y+=.2*math.sin(yaw)
        t=tr.update([car(x,y,yaw)],i*.1)[0];ids.append(t['id'])
    assert len(set(ids))==1
    assert abs(axis_difference(t['yaw'],.65))<.15
    assert np.allclose(t['size'][:2],[4,2],atol=.35)
    assert np.linalg.eigvalsh(t['cov']).min()>0


def test_bad_initial_axis_recovers_from_consistent_complete_observations():
    tr=ObstacleTracker(min_hits=1)
    first=car(10,yaw=math.pi/2)
    tr.update([first],0.)
    for i in range(1,70):t=tr.update([car(10)],i*.1)[0]
    assert tr.created==1
    assert abs(axis_difference(t['yaw'],0))<.08


def test_tiny_initial_box_can_grow_after_consistent_full_observations():
    tr=ObstacleTracker(min_hits=1)
    small=car(10);small['size']=np.array([2.,1.,1.5]);small['support_points']=None
    for i in range(10):tr.update([small],i*.1)
    for i in range(10,40):t=tr.update([car(10)],i*.1)[0]
    assert tr.created==1
    assert t['size'][0]>3.7 and t['size'][1]>1.8


def test_display_coasting_preserves_measurement_clock_and_expires():
    tr=ObstacleTracker(min_hits=1,max_age=.9)
    for i in range(20):t=tr.update([car(10.+.2*i)],i*.1)[0]
    stamp=tr.last_stamp;ident=t['id'];state=t['kf'].copy();cov=t['cov'].copy()
    shown=tr.preview(stamp+.7,.8)
    assert len(shown)==1 and shown[0]['coasting']
    assert tr.last_stamp==stamp and np.array_equal(t['kf'],state) and np.array_equal(t['cov'],cov)
    assert not tr.preview(stamp+.81,.8)
    # A delayed scan predates the display clock, but not the measurement clock.
    again=tr.update([car(10.+.2*25)],stamp+.5)[0]
    assert again['id']==ident and tr.created==1


def test_verified_motion_can_escape_a_bad_continuity_gate():
    tr=ObstacleTracker(min_hits=1,max_age=.9)
    for i in range(25):t=tr.update([car(10.+.2*i)],i*.1)[0]
    assert t['heading_policy'].trusted is not None
    t['yaw']=math.radians(60)
    for i in range(25,65):t=tr.update([car(10.+.2*i)],i*.1)[0]
    assert tr.created==1
    assert abs(axis_difference(t['yaw'],0))<.08
