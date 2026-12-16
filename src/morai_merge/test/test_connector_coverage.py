import math
import numpy as np
import pytest
from morai_merge.connector import connector
from morai_merge.coverage import lane_visibility,pose_at
from morai_merge.geometry import Line


def test_connector_starts_at_real_pose_and_changes_exactly_one_lane():
    target=Line([[-150,0],[350,0]])
    p=connector(target,[40,3.5,0,15.],140.,goal=np.array([300.,0.]))
    assert np.linalg.norm(p['xy'][0]-[40,3.5])<1e-9
    assert abs(p['yaw'][0])<.01 and abs(p['xy'][-1,1])<1e-9
    assert np.max(p['xy'][:,1])<=3.5+1e-9 and np.min(p['xy'][:,1])>=-1e-9
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p['xy'],axis=0),axis=1))]
    assert np.abs(np.gradient(p['yaw'],arc)).max()<.03
    assert not p['terminal']


def test_connector_retains_real_global_destination():
    p=connector(Line([[-150,0],[350,0]]),[40,3.5,0,15.],140.,goal=np.array([200.,0.]))
    assert p['terminal'] and np.linalg.norm(p['xy'][-1]-[200,0])<1e-9


@pytest.mark.parametrize('pose,end',[([40,7.,0,15.],140.),([40,3.5,0,15.],30.),([40,3.5,1.,15.],140.)])
def test_connector_rejects_skipping_lanes_late_start_and_heading_error(pose,end):
    with pytest.raises(ValueError):connector(Line([[-150,0],[350,0]]),pose,end)


def ground():
    x,y=np.meshgrid(np.arange(-110.,111.,.2),np.arange(-6.,7.,.2))
    return np.c_[x.ravel(),y.ravel(),np.zeros(x.size)]


def test_real_samples_can_cover_lane_but_roi_cannot_claim_extra_range():
    t=Line([[-200,0],[200,0]])
    full=lane_visibility(t,[0,0,0],[0,0,0],ground(),[-100,100,-20,20],[])
    short=lane_visibility(t,[0,0,0],[0,0,0],ground(),[-35,90,-20,20],[])
    assert full['rear_m']>=98 and full['front_m']>=98
    assert short['rear_m']<=35 and short['front_m']<=90


def test_missing_returns_and_occluders_shorten_observed_lane():
    t=Line([[-200,0],[200,0]]);g=ground();g=g[g[:,0]>-25]
    out=lane_visibility(t,[0,0,0],[0,0,0],g,[-100,100,-20,20],[])
    assert out['rear_m']<=26
    wall=np.array([[-20,-3],[-18,-3],[-18,3],[-20,3]])
    out=lane_visibility(t,[0,0,0],[0,0,0],ground(),[-100,100,-20,20],[wall])
    assert out['rear_m']<=20


def test_scan_pose_requires_real_bracketing_and_interpolates_heading_wrap():
    h=[(1.,[0.,0.,math.radians(179)]),(1.2,[2.,0.,math.radians(-179)])]
    p=pose_at(h,1.1)
    assert p[0]==pytest.approx(1.) and abs(abs(p[2])-math.pi)<.01
    with pytest.raises(ValueError):pose_at(h,1.3)

def test_actual_katri_merge_connector_passes_existing_road_and_body_validator():
    import json
    from pathlib import Path
    from morai_merge.map_sections import MergeMap
    from morai_navigation.lattice_inspection import InspectionConfig
    from morai_navigation.lattice_road import LatticeRoad
    from morai_navigation.local_route_core import LocalRouteSelector
    root=Path(__file__).resolve().parents[3]
    rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    d=json.loads((Path(__file__).parent/'fixtures/katri_merge_route.json').read_text())
    route=Line(d['points']);section=MergeMap(rows).sections(route,d['links'])[0]
    station=section.start_s+15.;point=route.at(station)
    pose=np.array([point[0],point[1],route.heading(station),15.])
    path=connector(section.target,pose,section.end_s-station,goal=route.points[-1,:2])
    cfg=InspectionConfig();cfg.cruise_mps=60/3.6
    validator=LocalRouteSelector(route.points[:,:2],LatticeRoad(rows,d['links'],True),cfg)
    assert validator.validate(path,pose,[])==(True,'VALIDATED')
