import struct
import numpy as np
import pytest
from morai_merge.ray_coverage import MoraiRays,ray_visibility
from morai_merge.geometry import Line
from morai_merge.gap import Policy,MergeAdvisor
from test_merge_core import scene,ego,coverage,object_at


def packets(distance=80.):
    result=[]
    for index in range(75):
        data=bytearray(1206)
        for block in range(12):
            struct.pack_into('<HH',data,block*100,0xeeff,index*480+block*40)
            for channel in range(32):struct.pack_into('<HB',data,block*100+4+3*channel,round(distance/.002),1)
        struct.pack_into('<I',data,1200,1234);data[1204:]=bytes([0x37,0x22])
        result.append((bytes(data),1_000_000_000+index*1000))
    return result


def test_complete_morai_rays_cover_near_field_without_near_ground_points():
    frame=MoraiRays(packets())
    out=ray_visibility(Line([[-200,0,0],[200,0,0]]),[0,3.5,0],
        [0,3.5,0,0],frame,[-100,100,-20,20],[],[0,0,1.5],np.eye(3))
    assert out['front_m']>=70 and out['rear_m']>=70
    assert out['range_cap_m']==80.


def test_ray_obstacles_and_roi_still_limit_visibility():
    frame=MoraiRays(packets());line=Line([[-200,0,0],[200,0,0]])
    wall=np.array([[-22,-5],[-20,-5],[-20,5],[-22,5]])
    out=ray_visibility(line,[0,0,0],[0,0,0,0],frame,[-35,90,-20,20],[wall],[0,0,1.5],np.eye(3))
    assert out['rear_m']<=22 and out['front_m']<=80.


@pytest.mark.parametrize('case',['missing','corrupt','zero'])
def test_unknown_or_incomplete_frame_cannot_manufacture_clear_range(case):
    rows=packets(0. if case=='zero'else 80.)
    if case=='missing':rows=rows[:-1]
    if case=='corrupt':rows[1]=(bytes(1206),rows[1][1])
    with pytest.raises(ValueError):MoraiRays(rows)


def test_no_return_rays_never_exceed_range_observed_in_same_frame():
    rows=packets(30.)
    changed=[]
    for data,t in rows:
        b=bytearray(data)
        for block in range(12):
            for channel in range(4,32):struct.pack_into('<H',b,block*100+4+3*channel,0)
        changed.append((bytes(b),t))
    frame=MoraiRays(changed,100.)
    assert frame.range_cap==30.
    assert not frame.clear([50,0,0],0.,np.array([0,0,1.5]),np.eye(3))


def test_safe_already_matched_gap_starts_without_extra_distance_or_delay():
    _,route,sections=scene()
    policy=Policy(minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1)
    a=MergeAdvisor(route,sections,policy)
    out=a.update(ego(1.,15.),[],coverage(),(1,0),1.)
    assert out['merge_allowed'] and out['state']=='MERGE_READY'


def test_immediate_policy_still_rejects_fast_rear_and_unmatched_speed():
    _,route,sections=scene();p=Policy(minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1)
    assert not MergeAdvisor(route,sections,p).update(ego(40.,15.),[object_at(1,20,speed=25.)],coverage(),(1,0),1.)['merge_allowed']
    assert not MergeAdvisor(route,sections,p).update(ego(40.,15.),[object_at(2,100.,speed=10.)],coverage(),(1,0),1.)['merge_allowed']


def test_empty_observed_target_lane_does_not_require_matching_an_imaginary_60kmh_car():
    _,route,sections=scene();p=Policy(minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1)
    out=MergeAdvisor(route,sections,p).update(ego(40.,13.8),[],coverage(),(1,0),1.)
    assert out['merge_allowed'] and out['gap']['speed_match_source']=='EMPTY_TARGET_LANE'
    assert out['gap']['mainline_speed_mps']==pytest.approx(60/3.6)

def test_same_frame_retains_original_packet_receipt_interval():
    f=MoraiRays(packets())
    assert f.start_stamp_s==1. and f.stamp_s==pytest.approx(1.000074)
    assert not f.start_stamp_s<=1.1<=f.stamp_s


def test_follow_configuration_uses_immediate_safe_gap_policy():
    import yaml
    from pathlib import Path
    d=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/merge_advisor.yaml').read_text())['merge_advisor']['ros__parameters']
    p=Policy(**{k:d[k]for k in Policy().__dict__ if k in d})
    _,r,ss=scene();out=MergeAdvisor(r,ss,p).update(ego(1.,15.),[],coverage(),(1,0),1.)
    assert out['merge_allowed']


def test_return_after_cross_section_is_not_a_one_metre_occlusion():
    frame=MoraiRays(packets())
    frame.ranges[0,:]=9.6
    assert frame.clear([9.,0.,0.],0.,np.array([0.,0.,1.5]),np.eye(3))
    frame.ranges[0,:]=8.9
    assert not frame.clear([9.,0.,0.],0.,np.array([0.,0.,1.5]),np.eye(3))
    assert frame.last_failure=='RAY_RETURN_OR_RANGE_LIMIT'


def test_actual_near_field_vertical_blind_spot_is_not_fabricated_clear():
    frame=MoraiRays(packets())
    assert not frame.clear([2.2376646,1.6834664,-.4391033],-.4391033,
        np.array([1.066,-.005,1.535]),np.eye(3))
    assert frame.last_failure=='NEAR_FIELD_OR_VERTICAL_BLIND_SPOT'
