import copy,json
import numpy as np
from morai_merge.executor import MergePathExecutor
from morai_navigation.plan_contract import GLOBAL_RETURN_STATUS
from test_merge_only_policy import merging
from test_coordinator import coordinator
from test_simulator_objects import supplemented,supplement
from test_merge_node import Capture


def _keep_lane(n,monkeypatch):
    supplement(n,1000.1);n.base=None
    original=n._merge_prefix
    def short(path,pose,objects,minimum_length=20.):
        result=original(path,pose,objects,minimum_length)
        if not path.get('global_follow'):
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(result['xy'],axis=0),axis=1))]
            keep=arc<=30.
            return dict(result,xy=result['xy'][keep],yaw=result['yaw'][keep],terminal=False)
        return result
    monkeypatch.setattr(n,'_merge_prefix',short);n.tick()
    assert n.output.msg.status=='MERGE_KEEP_LANE'
    return n.output.msg


def test_keep_lane_route_slice_uses_route_steering_limit(merging,monkeypatch):
    n=merging;msg=_keep_lane(n,monkeypatch)
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(msg)
        assert e.candidate.status==GLOBAL_RETURN_STATUS
        e.tick()
        status=json.loads(e.status_pub.msg.data)
        assert e.output.msg.valid and not e.output.msg.blocked,status
        # The executor validates it as global-route geometry (route limit),
        # not as an avoidance curve, and does not extend it.
        assert 'global_follow_extension' not in status
    finally:e.destroy_node()


def test_keep_lane_with_route_seam_beyond_avoidance_limit_still_executes(merging,monkeypatch):
    n=merging;msg=copy.deepcopy(_keep_lane(n,monkeypatch))
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(msg);e.tick()
        base=e.validator.base
        xy,yaw=e.geometry
        i=len(xy)//2
        # 0.163/m bend (map seam) inside the route limit, outside 0.13/m.
        bent=dict(xy=xy.copy(),yaw=yaw.copy(),global_follow=True)
        s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        k=np.where((s>s[i])&(s<s[i]+1.),.163,0.)
        h=yaw[0]+np.r_[0.,np.cumsum(k[1:]*np.diff(s))]
        bent['yaw']=h;bent['xy']=xy[0]+np.c_[np.r_[0.,np.cumsum(np.cos(h[1:])*np.diff(s))],np.r_[0.,np.cumsum(np.sin(h[1:])*np.diff(s))]]
        from morai_navigation.turn_connector import bounded_curvature
        assert not bounded_curvature(bent['xy'],bent['yaw'],min(base.cfg.max_curvature,base.cfg.route_curvature_limit))
        assert bounded_curvature(bent['xy'],bent['yaw'],base.cfg.route_curvature_limit)
    finally:e.destroy_node()
