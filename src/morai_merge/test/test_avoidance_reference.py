"""Ordinary lane-change completion replaces the reference, not the mission."""
import json,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from vehicle_state_interface_msgs.msg import RoutePlan
from morai_navigation.lattice_inspection import InspectionConfig,inspect_candidates,resample_curve
from morai_navigation.local_route_core import LocalRouteSelector
from morai_navigation.lattice_geometry import frenet_curve
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.committed_reference import decode_reference
from morai_merge.avoidance_reference import AvoidanceRouter,completed_lane_change,validate_reference


@pytest.fixture
def lanes(tmp_path):
    nodes=[];rows=[]
    for key,y,side,neighbor in [('old',0.,'left','new'),('new',3.5,'right','old')]:
        for i,x in enumerate((0.,300.)):nodes.append(dict(idx=key+str(i),point=[x,y,0.]))
        row=dict(idx=key,points=[[float(x),y,0.]for x in range(301)],
            from_node_idx=key+'0',to_node_idx=key+'1',width_start=3.5,width_end=3.5)
        row.update({'can_move_'+side+'_lane':True,side+'_lane_change_dst_link_idx':neighbor})
        rows.append(row)
    (tmp_path/'link_set.json').write_text(json.dumps(rows))
    (tmp_path/'node_set.json').write_text(json.dumps(nodes))
    route=RoutePlan();route.header.frame_id='mgeo_local';route.header.stamp.sec=1000;route.map_id=1;route.link_ids=['old']
    for x in np.arange(0.,250.5,.5):
        p=PoseStamped();p.pose.position.x=float(x);p.pose.orientation.w=1.;route.poses.append(p)
    return SimpleNamespace(rows={r['idx']:r for r in rows},route=route,
        road=LatticeRoad(rows,['old']),cfg=InspectionConfig(),router=AvoidanceRouter(tmp_path),
        reference=np.c_[np.arange(0.,250.5,.5),np.zeros(501)])


@pytest.mark.parametrize('pose,expected',[
    ([50.,3.5,0.,5.],'new'),([50.,3.9,0.,5.],'new'),([50.,0.,0.,5.],None),([50.,2.5,0.,5.],None),
    ([50.,3.5,.2,5.],None),([50.,3.5,math.pi,5.],None)])
def test_only_completed_permitted_adjacent_change_triggers(lanes,pose,expected):
    assert completed_lane_change(lanes.rows,lanes.reference,np.array(pose),lanes.road.allowed_links)==expected
    lanes.rows['old']['can_move_left_lane']=False
    assert completed_lane_change(lanes.rows,lanes.reference,np.array(pose),lanes.road.allowed_links)is None


def test_new_lane_route_keeps_destination_and_does_not_immediately_return(lanes):
    s=lanes;pose=np.array([50.,3.5,0.,5.])
    result=s.router.build(s.route,'new',pose,[],s.road,s.cfg,1001.,1)
    data=result['data'];xy=data['xy']
    assert data['route']==[1000,0] and data['merge_key']=='avoidance:new'
    np.testing.assert_array_equal(xy[0],pose[:2]);np.testing.assert_array_equal(xy[-1],[250.,0.])
    assert np.max(abs(xy[(xy[:,0]>=50.)&(xy[:,0]<=109.),1]-3.5))<1e-6
    assert data['generation']==1
    validate_reference(data,np.array([58.,3.5,0.,5.]),[],s.road,s.cfg)
    with pytest.raises(ValueError,match='REFERENCE_ROUTE_MISMATCH'):
        other=RoutePlan();other.header=s.route.header;other.header.stamp.sec=1002
        decode_reference(result['raw'],other,s.road,s.cfg,1002.)


def test_current_obstacle_rejects_new_reference(lanes):
    s=lanes;pose=np.array([50.,3.5,0.,5.])
    result=s.router.build(s.route,'new',pose,[],s.road,s.cfg,1001.,1)
    obstacle=dict(id=1,center=np.array([70.,3.5,1.]),size=np.array([4.,2.,2.]),yaw=0.)
    with pytest.raises(ValueError,match='FULL_BODY_COLLISION'):
        validate_reference(result['data'],pose,[obstacle],s.road,s.cfg)


def test_short_destination_does_not_require_impossible_sixty_metre_hold(lanes):
    s=lanes;s.route.poses=s.route.poses[:241]
    result=s.router.build(s.route,'new',np.array([50.,3.5,0.,5.]),[],s.road,s.cfg,1001.,1)
    np.testing.assert_array_equal(result['data']['xy'][-1],[120.,0.])


def test_small_lane_center_error_has_continuous_entry(lanes):
    s=lanes;pose=np.array([50.,3.3,.03,5.])
    result=s.router.build(s.route,'new',pose,[],s.road,s.cfg,1001.,1)
    xy=result['data']['xy'];np.testing.assert_array_equal(xy[0],pose[:2])
    assert np.linalg.norm(xy[-1]-[250.,0.])<1e-9
    assert abs(result['data']['prefix_yaw'][0]-pose[2])<.02


def test_waiting_for_replan_retains_safe_avoidance_even_after_old_lane_clears(lanes):
    s=lanes;e=LocalRouteSelector(s.reference,s.road,s.cfg,prioritize_global_return=True)
    e.avoidance_global_replan_enabled=True
    samples=np.arange(0.,151.,.25);positions=np.c_[samples,np.zeros(len(samples))]
    xy=frenet_curve(samples,positions,np.zeros(len(samples)),0.,0.,3.5,25.)
    xy,yaw,_=resample_curve(xy,.25)
    e.active=dict(xy=xy,yaw=yaw,offset=3.5,end_station=150.)
    e.pass_station=30.;e.mode='FOLLOW_LOCAL'
    for i,x in enumerate((45.,46.,47.,48.)):
        pose=np.array([x,3.5,0.,5.]);report=inspect_candidates(pose,[],s.cfg,s.reference,reference_source='GLOBAL_PATH')
        output=e.update(report,pose,[],1001.+i*.2,i)
        assert output['state']=='FOLLOW_LOCAL' and output['speed_mps']>0.
        assert output['reason'].startswith('KEEP_CHANGED_LANE')
        assert abs(output['path']['offset']-3.5)<1e-9
        assert not output['path'].get('priority_return')


@pytest.mark.parametrize('new_obstacle',[False,True])
def test_connected_update_reaches_planner_executor_once_without_mission_reset(lanes,new_obstacle):
    import copy,rclpy
    from rclpy.time import Time
    from std_msgs.msg import String
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel,TrackedObstacles,TrackedObstacle,LocalPlan
    from morai_merge.coordinator import MergeCoordinator
    from morai_merge.executor import MergePathExecutor
    from morai_navigation.lattice_route_planner import LatticeRoutePlanner
    class Capture:
        def __init__(self):self.messages=[]
        def publish(self,msg):self.messages.append(msg)
    s=lanes;nodes=[]
    rclpy.init(args=['--ros-args','-p','map_path:='+str(s.router.map_path),
        '-p','coverage_source:=external','-p','merge_global_reference_enabled:=true',
        '-p','avoidance_global_replan_enabled:=true','-p','committed_reference_enabled:=true',
        '-p','retain_ordinary_lattice_geometry:=true','-p','guard_preview_enabled:=false'])
    try:
        n=MergeCoordinator();nodes.append(n)
        p=LatticeRoutePlanner();nodes.append(p)
        e=MergePathExecutor();nodes.append(e)
        for node in nodes:
            node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1001.))
            node.on_route(s.route)
        n.reference_update_pub=Capture()
        p.reference_status_pub=Capture();p.active_reference_pub=Capture();e.reference_status_pub=Capture()
        state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=Time(seconds=1001.).to_msg()
        state.map_id=1;state.status=state.VALID;state.pose.position.x=50.;state.pose.position.y=3.5
        state.pose.orientation.w=1.;state.twist.linear.x=5.;n.on_state(state)
        obs=TrackedObstacles();obs.header=state.header;obs.map_id=1;obs.valid=True;n.on_objects(obs)
        msg=LocalPlan();msg.header=state.header;msg.route_header=s.route.header;msg.map_id=1
        msg.valid=True;msg.blocked=False;msg.status='FOLLOW_LOCAL'
        report=dict(state='NO_MERGE_AHEAD')
        n.update_avoidance_reference(1001.,msg,report)
        assert n.avoidance_future is not None
        n.avoidance_future.result(timeout=5.)
        if new_obstacle:
            from geometry_msgs.msg import Point
            o=TrackedObstacle();o.id=99;o.pose.position.x=70.;o.pose.position.y=3.5;o.pose.position.z=1.
            o.pose.orientation.w=1.;o.size.x=4.;o.size.y=2.;o.size.z=2.;o.last_observed_stamp=state.header.stamp
            for x,y in [(68.,2.5),(72.,2.5),(72.,4.5),(68.,4.5)]:
                point=Point();point.x=x;point.y=y;o.occupied_footprint.append(point)
            n.objects.objects.append(o)
        n.update_avoidance_reference(1001.,msg,report)
        if new_obstacle:
            assert n.avoidance_reference_audit['state']=='REJECTED'
            assert 'FULL_BODY_COLLISION'in n.avoidance_reference_audit['reason']
            assert not n.reference_update_pub.messages and n.reference_active is None
            assert p.reference_revision==e.reference_revision==0
            return
        assert n.avoidance_reference_audit['state']=='PUBLISHED'
        packet=n.reference_update_pub.messages[-1]
        geometry=object();previous=object();e.geometry=geometry;e.last_validated=previous
        p.reference_inbox.put(packet);p.consume_committed_reference()
        e.reference_inbox.put(packet);e.consume_committed_reference()
        assert p.reference_id==e.reference_id==n.reference_active['id']
        assert p.route is s.route and e.route is s.route
        assert e.geometry is geometry and e.last_validated is previous
        assert p.reference_update_reason=='COMMITTED_AVOIDANCE_REFERENCE'
        np.testing.assert_array_equal(p.reference,e.validator.reference)
        np.testing.assert_array_equal(p.reference[-1],[250.,0.])
        for _ in range(3):n.update_avoidance_reference(1001.,msg,report)
        assert len(n.reference_update_pub.messages)==1
        # A new user route invalidates any outstanding avoidance computation.
        from concurrent.futures import Future
        n.avoidance_future=Future();n.avoidance_owner=n.route;future=n.avoidance_future
        changed=copy.deepcopy(s.route);changed.header.stamp.sec=1002;n.on_route(changed)
        assert future.cancelled() and n.avoidance_future is None and n.reference_generation==0
    finally:
        for node in reversed(nodes):node.destroy_node()
        rclpy.shutdown()
