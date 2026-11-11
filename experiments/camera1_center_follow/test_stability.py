"""Timestamp alignment, bounded filtering and delayed noisy-lane tracking."""
import math
import numpy as np
import pytest

from core import Settings,Slew,center_path,pursuit
from stability import MotionHistory,LaneStabilizer,rebase,forward_only
from test_center_follow import lane,POSE
from far_detector import FarLaneDetector
from morai_camera.lane_core import LaneDetector


def path(stamp=1000.,offset=0.):
    return dict(stamp=stamp,xy=np.column_stack((np.linspace(4.,18.,80),np.full(80,offset))),width_m=3.5)


def test_measured_translation_and_rotation_move_only_observed_points():
    points=np.array([[10.,1.],[15.,1.]])
    moved=rebase(points,[0.,0.,0.],[2.,0.,0.])
    np.testing.assert_allclose(moved,[[8.,1.],[13.,1.]])
    turned=rebase(points,[0.,0.,0.],[0.,0.,math.pi/2])
    np.testing.assert_allclose(turned,[[1.,-10.],[1.,-15.]],atol=1e-12)


def test_pose_history_interpolates_and_rejects_missing_or_discontinuous_history():
    h=MotionHistory();h.add(1000.,[0.,0.,math.radians(179)],10.,1,'local')
    h.add(1000.1,[1.,0.,math.radians(-179)],10.,1,'local')
    mid=h.at(1000.05);assert mid[0]==pytest.approx(.5)
    assert abs(abs(mid[2])-math.pi)<1e-8
    with pytest.raises(ValueError):h.at(999.98)  # no backwards motion guess
    with pytest.raises(ValueError):h.at(1000.4)
    old=h.generation;h.add(1000.2,[20.,0.,0.],10.,1,'local')
    assert h.generation>old
    with pytest.raises(ValueError):h.at(1000.1)


def test_duplicate_frame_moves_with_ego_without_reapplying_filter():
    f=LaneStabilizer();f.update(path(),[0.,0.,0.],'route')
    new=path(1000.05,.2);new['xy'][:,0]-=1.
    smoothed=f.update(new,[1.,0.,0.],'route')
    interior=(smoothed['xy'][:,0]>7.)&(smoothed['xy'][:,0]<13.)
    assert 0.<np.mean(smoothed['xy'][interior,1])<.15
    again=f.update(new,[2.,0.,0.],'route')
    np.testing.assert_allclose(again['xy'][:,1],smoothed['xy'][:,1])
    np.testing.assert_allclose(again['xy'][:,0],smoothed['xy'][:,0]-1.)
    assert again['stamp']==1000.05


def test_changing_observed_overlap_does_not_create_a_false_curvature_spike():
    f=LaneStabilizer();f.update(path(),[0.,0.,0.],1)
    current=path(1000.2,.1);current['xy'][:,0]+=1.
    result=f.update(current,[0.,0.,0.],1)
    desired=pursuit(result,60/3.6,Settings())
    # A ten-centimetre detection shift used to make a hard join near x=18m.
    # The tapered correction must leave a gradual curve and no low-speed cap.
    assert desired['target_mps']*3.6>40.
    assert result['xy'][-1,0]==19. and abs(result['xy'][-1,1]-.1)<.01


def test_dropped_pose_samples_use_bounded_measured_bracket_only():
    h=MotionHistory();h.add(1000.,[0.,0.,0.],10.,1,'local')
    h.add(1000.22,[2.2,0.,0.],10.,1,'local')
    np.testing.assert_allclose(h.at(1000.11),[1.1,0.,0.])
    np.testing.assert_allclose(h.at(1000.3),[3.,0.,0.])
    with pytest.raises(ValueError):h.at(1000.5)
    generation=h.generation
    h.add(1000.6,[6.,0.,0.],10.,1,'local')
    assert h.generation>generation
    with pytest.raises(ValueError):h.at(1000.3)


def test_outlier_retains_original_source_time_instead_of_claiming_new_evidence():
    f=LaneStabilizer();f.update(path(),[0.,0.,0.],1)
    bad=path(1000.05,1.5);held=f.update(bad,[0.,0.,0.],1)
    assert held['stamp']==1000. and f.audit['mode']=='OUTLIER_HELD'
    np.testing.assert_allclose(held['xy'][:,1],0.)
    fresh=f.update(path(1000.1,.02),[0.,0.,0.],1)
    assert fresh['stamp']==1000.1
    # A new scene does not inherit the previous scene's central line.
    other=f.update(path(1000.2,.8),[0.,0.,0.],2)
    np.testing.assert_allclose(other['xy'][:,1],.8)


def test_compensation_discards_passed_points_but_never_extends_end():
    p=path();p['xy']=rebase(p['xy'],[0,0,0],[5,0,0]);result=forward_only(p)
    assert result['xy'][0,0]>=.3 and result['xy'][-1,0]==13.


def test_high_speed_rate_and_small_steering_deadband():
    cfg=Settings();s=Slew()
    _,angle=s.update(dict(angle=.4,target_mps=60/3.6),.05,cfg,60/3.6)
    assert angle==pytest.approx(math.radians(25.)*.05)
    s.reset()
    for _ in range(10):s.update(dict(angle=math.radians(.08),target_mps=1.),.05,cfg,60/3.6)
    assert s.angle==0.


def test_fast_native_hd_row_grouping_matches_original_robust_fit():
    rng=np.random.default_rng(12);ys=np.repeat(np.arange(1080),17)
    xs=np.rint(480.+50*(ys/1079)**2+rng.normal(0,4,len(ys))).astype(int)
    order=rng.permutation(len(xs));xs=xs[order];ys=ys[order]
    original=LaneDetector.fit_curve(xs,ys,1080);fast=FarLaneDetector.fit_curve(xs,ys,1080)
    np.testing.assert_allclose(original[0],fast[0],rtol=0,atol=1e-12)
    assert original[1:]==fast[1:]


def delayed_lateral_model(stable):
    # Fixed 60km/h lateral-only bicycle model: same speed and same camera
    # perturbations in both runs. This is not a MORAI road-test claim.
    cfg=Settings();speed=60/3.6;dt=.05
    pose=np.array([0.,.35,0.]);queue=[];last=None;history=MotionHistory()
    filt=LaneStabilizer();slew=Slew();angle=0.;errors=[];commands=[]
    for i in range(400):
        now=1000.+i*dt;history.add(now,pose,speed,1,'local')
        if i%2==0:
            p=pose.copy();jitter=.08*math.sin(i*1.7)+.025*math.cos(i*.9)
            data=lane(lambda xx:(-p[1]-xx*math.sin(p[2]))/math.cos(p[2])+jitter,
                      stamp=now,far_m=15.)
            observed=center_path(data,POSE,now,cfg)
            queue.append((i+3,observed,p))
        while queue and queue[0][0]<=i:_,last,source_pose=queue.pop(0)
        if last is not None:
            if stable:
                aligned=forward_only(dict(last,xy=rebase(last['xy'],source_pose,pose)))
                checked=filt.update(aligned,pose,1)
                desired=pursuit(checked,speed,cfg)
                _,angle=slew.update(desired,dt,cfg,speed)
            else:
                desired=pursuit(last,speed,cfg)
                angle+=float(np.clip(desired['angle']-angle,-math.radians(45)*dt,math.radians(45)*dt))
            commands.append(angle)
        pose[2]+=speed/cfg.wheelbase_m*math.tan(angle)*dt
        pose[0]+=speed*math.cos(pose[2])*dt;pose[1]+=speed*math.sin(pose[2])*dt
        errors.append(abs(pose[1]))
    return dict(rms=float(np.sqrt(np.mean(np.square(errors[100:])))),maximum=max(errors),
                steering_variation=float(np.abs(np.diff(commands)).sum()))


def test_delay_compensation_reduces_steering_chatter_without_lateral_drift():
    before=delayed_lateral_model(False);after=delayed_lateral_model(True)
    assert after['steering_variation']<before['steering_variation']*.65
    assert after['maximum']<.65
    assert after['rms']<max(.05,before['rms']*1.2)


def test_far_width_uncertainty_trims_prefix_without_inventing_observation():
    data=lane(far_m=15.);width=data['image_width'];scale=(width-1)/5.6
    # Width rises from 1.65m far away to 2.0m in the near observed area.
    center=np.array(data['center']['coefficients'])
    difference=np.array([0.,.35,1.65])*scale
    data['left']['coefficients']=(center-difference/2).tolist()
    data['right']['coefficients']=(center+difference/2).tolist()
    p=center_path(data,POSE,1000.,Settings())
    assert p['pair_support_trimmed']
    assert 5.<p['xy'][-1,0]<15.
    assert p['width_m']>=1.8
    assert p['stamp']==1000.


def test_invalid_near_width_cannot_be_skipped_for_a_far_good_pair():
    data=lane(far_m=15.);scale=(data['image_width']-1)/5.6
    center=np.array(data['center']['coefficients']);difference=np.array([0.,-.35,2.]) *scale
    data['left']['coefficients']=(center-difference/2).tolist()
    data['right']['coefficients']=(center+difference/2).tolist()
    with pytest.raises(ValueError,match='INVALID_LANE_PAIR'):center_path(data,POSE,1000.,Settings())
