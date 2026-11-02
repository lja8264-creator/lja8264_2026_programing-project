"""Retain the selected local approach only while the blocked tail is distant."""
import numpy as np
import pytest
from morai_navigation.local_route_core import LocalRouteSelector
from morai_navigation.lattice_inspection import InspectionConfig

class Road:
    def contains(self, points, yaw):
        return bool((abs(points[:, :, 1]) < 8.).all())

def scene():
    ref=np.c_[np.arange(0., 160.25, .25), np.zeros(641)]
    core=LocalRouteSelector(ref,Road(),InspectionConfig(transition=16.),
        prefix_braking=(.85,1.),avoidance_distance_enabled=True)
    xy=np.c_[np.arange(0.,40.25,.25),np.full(161,2.6)]
    core.active=dict(xy=xy,yaw=np.zeros(len(xy)),offset=2.6,end_station=40.,global_follow=False)
    return core,np.array([0.,2.6,0.,3.])

def obstacle(x):
    return dict(id=7,center=np.array([x,2.6,1.]),size=np.array([4.,1.8,1.5]),yaw=0.)

def test_far_blocked_tail_retains_exact_checked_local_prefix():
    core,pose=scene(); objects=[obstacle(34.)]
    kept=core.committed(pose,objects,0.,40.)
    assert kept is not None and kept['braking_prefix'] and kept['window_limited']
    assert kept['local_approach_validation']['accepted']
    assert core.validate(kept,pose,objects)[0]
    assert kept['xy'][-1,0]<30.
    assert np.all(kept['xy'][:,1]==2.6)
    assert core.finite_prefix_speed(kept,pose,core.cfg.cruise_mps)>=pose[3]

@pytest.mark.parametrize('x,speed',[(12.,3.),(34.,12.),(0.,0.)])
def test_near_or_high_speed_blocker_does_not_hold_old_local_approach(x,speed):
    core,pose=scene();pose[3]=speed
    assert core.committed(pose,[obstacle(x)],0.,40.) is None

def test_local_approach_cannot_bypass_road_validation():
    core,pose=scene()
    core.road.contains=lambda *args: False
    assert core.committed(pose,[obstacle(34.)],0.,40.) is None
