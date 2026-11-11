import json,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped,Point
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import RoutePlan,CmdAndPoseVel,TrackedObstacles,TrackedObstacle,LocalPlan,LidarObstacles
from morai_merge.coordinator import MergeCoordinator
from morai_navigation.local_path_executor import LocalPathExecutor
from test_merge_core import scene
from test_merge_node import Capture,stamp


@pytest.fixture
def coordinator(tmp_path):
    m,route,_=scene();rows=list(m.rows.values())
    rows[0].update(can_move_left_lane=True,left_lane_change_dst_link_idx='main')
    rows[1].update(can_move_right_lane=True,right_lane_change_dst_link_idx='ramp')
    (tmp_path/'link_set.json').write_text(json.dumps(rows))
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path),'-p','coverage_source:=external','-p','max_speed_kmh:=60.0'])
    n=MergeCoordinator();n.output=Capture();n.status=Capture();n.intent=Capture();n.target_pub=Capture()
    n.reference_pub=Capture();n.control_status=Capture();n.test_time=1000.
    n.execution_obstacles_pub=Capture()
    n.candidate_markers_pub=Capture();n.candidate_status_pub=Capture()
    n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:stamp(n.test_time),nanoseconds=round(n.test_time*1e9)))
    msg=RoutePlan();msg.header.frame_id=n.frame;msg.header.stamp=stamp(1000.);msg.map_id=1;msg.link_ids=['ramp','out']
    for p in route.slice(0.,route.length,step=.5):
        q=PoseStamped();q.pose.position.x=float(p[0]);q.pose.position.y=float(p[1]);q.pose.orientation.w=1.;msg.poses.append(q)
    n.on_route(msg)
    yield n
    n.destroy_node();rclpy.shutdown()


def feed(n,t,xy=(40.,3.5),yaw=0.,speed=15.,coverage=True,rear=None):
    n.test_time=t
    s=CmdAndPoseVel();s.header.frame_id=n.frame;s.header.stamp=stamp(t);s.status=s.VALID;s.map_id=1
    s.pose.position.x=float(xy[0]);s.pose.position.y=float(xy[1]);s.pose.orientation.z=math.sin(yaw/2);s.pose.orientation.w=math.cos(yaw/2)
    s.twist.linear.x=speed;n.on_state(s)
    objects=TrackedObstacles();objects.header=s.header;objects.valid=True;objects.map_id=1
    if rear is not None:
        x,v=rear;o=TrackedObstacle();o.id=1;o.pose.orientation.w=1.;o.pose.position.x=x;o.pose.position.z=1.
        o.size.x=4.;o.size.y=2.;o.size.z=2.;o.motion_verified=True;o.velocity.x=v;o.last_observed_stamp=stamp(t)
        for a,b in [(x-2,-1),(x+2,-1),(x+2,1),(x-2,1)]:
            p=Point();p.x=float(a);p.y=float(b);o.occupied_footprint.append(p)
        objects.objects.append(o)
    n.on_objects(objects)
    if coverage:
        observed=s.header.stamp.sec+s.header.stamp.nanosec/1e9
        n.on_coverage(String(data=json.dumps(dict(stamp_s=observed,frame_id=n.frame,map_id=1,route_stamp=n.route_key,
            target_link='main',valid=True,occluded=False,front_m=100.,rear_m=150.))))
    else:n.coverage=None
    base=LocalPlan();base.header=s.header;base.route_header=n.route.header;base.map_id=1;base.obstacle_stamp=stamp(t)
    base.valid=True;base.blocked=False;base.status='FOLLOW_GLOBAL';base.target_speed_mps=60/3.6
    begin=max(0.,n.advisor.route.project(xy).station-.25)
    pts=n.advisor.route.slice(begin,min(n.advisor.route.length,begin+80.),step=.25)
    for i,p in enumerate(pts):
        q=PoseStamped();q.header=s.header;q.pose.position.x=float(p[0]);q.pose.position.y=float(p[1])
        v=pts[min(len(pts)-1,i+1)]-pts[max(0,i-1)];a=math.atan2(v[1],v[0]);q.pose.orientation.z=math.sin(a/2);q.pose.orientation.w=math.cos(a/2)
        base.poses.append(q)
    n.on_base(base)


def ready(n):
    for t in [1000.,1000.2,1000.4]:feed(n,t);n.tick()
    assert n.committed is not None,json.loads(n.control_status.msg.data)


def test_connected_proposal_reaches_unchanged_executor(coordinator):
    n=coordinator;ready(n)
    assert n.output.msg.valid and n.output.msg.status=='FOLLOW_LOCAL'
    assert n.output.msg.route_header==n.route.header
    e=LocalPathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.objects);e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
        assert abs(e.output.msg.poses[-1].pose.position.y)<.01
    finally:e.destroy_node()


def test_non_merge_keeps_lattice_geometry_stamp_and_speed(coordinator):
    n=coordinator;n.advisor.sections=[];feed(n,1000.);n.tick()
    assert n.output.msg==n.base


def test_rear_unknown_keeps_ramp_and_never_starts_merge(coordinator):
    n=coordinator
    for t in [1000.,1000.2,1000.4]:feed(n,t,coverage=False);n.tick()
    assert n.committed is None and n.output.msg.status=='FOLLOW_LOCAL'
    assert n.output.msg.target_speed_mps>0.


def test_gap_loss_before_departure_retains_merge_instead_of_returning_to_ramp(coordinator):
    n=coordinator;ready(n);committed=n.committed
    feed(n,1000.5,rear=(38.,0.));n.tick()
    assert n.committed is committed and not n.committed['departed']
    assert n.output.msg.blocked and not n.output.msg.valid
    assert 'MERGE_GAP_OR_VISIBILITY_LOST'in n.output.msg.status
    assert json.loads(n.control_status.msg.data)['phase']=='MERGING'


def advance_on_commit(n,end_distance=22.):
    path=n.committed['path'];xy=path['xy'];yaw=path['yaw']
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    for d in np.arange(2.,end_distance+.01,2.):
        i=int(np.searchsorted(arc,d));feed(n,1000.4+d/15.,xy=xy[i],yaw=yaw[i]);n.tick()
        assert n.committed is not None and n.output.msg.valid,(json.loads(n.control_status.msg.data),n.last_report)
    return xy[i],yaw[i],1000.4+d/15.


def test_gap_loss_after_departure_stops_without_snap_back(coordinator):
    n=coordinator;ready(n);xy,yaw,t=advance_on_commit(n)
    feed(n,t+.1,xy=xy,yaw=yaw,rear=(float(xy[0]-20),25.));n.tick()
    assert n.committed is not None and n.committed['departed']
    assert n.output.msg.blocked and not n.output.msg.valid
    assert 'MERGE_GAP_OR_VISIBILITY_LOST'in n.output.msg.status


def test_stale_lattice_message_is_not_restamped(coordinator):
    n=coordinator;n.advisor.sections=[];feed(n,1000.);old=n.base.header.stamp
    n.test_time=1000.6;n.tick()
    assert n.output.msg.header.stamp==old
    n.test_time=1001.;n.tick()
    assert n.output.msg.blocked


def test_route_change_discards_committed_maneuver(coordinator):
    n=coordinator;ready(n)
    r=RoutePlan();r.header.frame_id=n.frame;r.header.stamp=stamp(1001.);r.map_id=1
    n.on_route(r);n.tick()
    assert n.committed is None and n.output.msg.blocked

def test_merging_keeps_same_world_curve_until_valid_global_handoff(coordinator):
    n=coordinator;ready(n);path=n.committed['path'];xy=path['xy'];yaw=path['yaw']
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    completed=False
    for d in np.arange(2.,155.,2.):
        i=int(np.searchsorted(arc,d));feed(n,1000.4+d/15.,xy=xy[i],yaw=yaw[i]);n.tick()
        assert n.output.msg.valid,json.loads(n.control_status.msg.data)
        if n.committed is None:
            assert xy[i,0]>182.
            assert json.loads(n.control_status.msg.data)['phase']=='RETURNED_GLOBAL'
            completed=True;break
        assert np.array_equal(n.committed['path']['xy'],xy)
    assert completed


def test_new_obstacle_is_rejected_by_existing_executor_after_handoff(coordinator):
    n=coordinator;ready(n);proposal=n.output.msg
    e=LocalPathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        feed(n,1000.5,rear=(80.,0.))
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.objects);e.on_candidate(proposal);e.tick()
        assert e.output.msg.blocked and not e.output.msg.valid
        assert 'COLLISION'in e.output.msg.status
    finally:e.destroy_node()


def test_lost_inputs_after_commit_never_fall_back_to_lattice(coordinator):
    n=coordinator;ready(n);n.test_time=1001.5;n.tick()
    assert n.committed is not None and n.output.msg.blocked
    assert 'MERGE_INPUT_UNAVAILABLE'in n.output.msg.status

def test_merge_source_watchdog_revokes_retained_geometry_without_editing_executor(coordinator):
    from morai_merge.executor import MergePathExecutor
    import time
    n=coordinator;ready(n)
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.objects);e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid
        e.merge_received_at=time.monotonic()-1.
        e.tick()
        assert e.output.msg.blocked
        assert 'MERGE_COORDINATOR_HEARTBEAT_STALE'in e.output.msg.status
    finally:e.destroy_node()

def test_morai_mode_registers_python_callback_with_rclpy(tmp_path,monkeypatch):
    import sys
    m,_,_=scene();(tmp_path/'link_set.json').write_text(json.dumps(list(m.rows.values())))
    # A generated ROS message class exercises rclpy's callback inspection even
    # when the optional vendor message wheel is absent in the test environment.
    monkeypatch.setitem(sys.modules,'velodyne_msgs',SimpleNamespace())
    monkeypatch.setitem(sys.modules,'velodyne_msgs.msg',SimpleNamespace(VelodyneScan=LidarObstacles))
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path),'-p','coverage_source:=morai_rays'])
    n=None
    try:
        n=MergeCoordinator()
        assert n.count_subscribers('/velodyne_packets')==1
    finally:
        if n:n.destroy_node()
        rclpy.shutdown()
