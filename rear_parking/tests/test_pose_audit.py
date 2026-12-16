import math
import numpy as np
import pytest
from parking_rl.morai_pose_audit import windows,estimate,validation_error


def series(offset,bias):
    rows=[]
    for phase,kappa in [('left',.08),('right',-.06),('other',.12)]:
        for t in np.arange(0.,4.1,.1):
            theta=.5*kappa*t
            x=math.sin(theta)/kappa+offset*math.cos(theta)
            y=(1-math.cos(theta))/kappa+offset*math.sin(theta)
            rows.append(dict(phase=phase,time=float(t),speed=.5,raw_steer=math.atan(2.7*kappa),yaw=theta+bias,x=x,y=y))
    return rows


def test_heading_mismatch_is_not_misidentified_as_axle_offset():
    r=windows(series(1.1,.025));candidate=estimate(r)
    assert abs(candidate['heading_minus_motion_rad']-.025)<1e-8
    assert abs(candidate['offset_forward_of_rear_axle_m']-1.1)<1e-8
    assert validation_error(candidate,windows(series(1.1,.025)))<1e-9
    for phase in ['left','right','other']:
        selected=[x for x in r if x['phase']==phase]
        assert all(a['end']<=b['start'] for a,b in zip(selected,selected[1:]))


def test_straight_only_cannot_certify_pose_origin():
    with pytest.raises(ValueError,match='independent steady turns'):estimate([])
