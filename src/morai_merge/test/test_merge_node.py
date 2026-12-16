import json,time
from pathlib import Path
from types import SimpleNamespace
import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import RoutePlan,CmdAndPoseVel,TrackedObstacles
from morai_merge.node import MergeAdvisorNode
from test_merge_core import scene

class Capture:
    def publish(self,m):self.msg=m

@pytest.fixture
def node(tmp_path):
    m,route,_=scene()
    (tmp_path/'link_set.json').write_text(json.dumps(list(m.rows.values())))
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path)])
    n=MergeAdvisorNode()
    n.status=Capture();n.intent=Capture();n.target_pub=Capture();n.reference_pub=Capture()
    n.test_time=1000.
    n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:stamp(n.test_time)))
    msg=RoutePlan();msg.header.frame_id=n.frame;msg.header.stamp=stamp(1000.);msg.map_id=1
    msg.link_ids=['ramp','out']
    for point in route.points:
        p=PoseStamped();p.pose.position.x=float(point[0]);p.pose.position.y=float(point[1]);p.pose.position.z=float(point[2]);p.pose.orientation.w=1.
        msg.poses.append(p)
    n.on_route(msg)
    yield n
    n.destroy_node();rclpy.shutdown()


def stamp(t):return Time(sec=int(t),nanosec=round((t-int(t))*1e9))


def feed(n,t,*,coverage=True,object_stamp=None):
    n.test_time=t
    s=CmdAndPoseVel();s.header.frame_id=n.frame;s.header.stamp=stamp(t);s.map_id=1;s.status=s.VALID
    s.pose.position.x=40.;s.pose.position.y=3.5;s.pose.orientation.w=1.;s.twist.linear.x=15.
    n.on_state(s)
    o=TrackedObstacles();o.header.frame_id=n.frame;o.header.stamp=stamp(t if object_stamp is None else object_stamp)
    o.map_id=1;o.valid=True;n.on_objects(o)
    if coverage:
        n.on_coverage(String(data=json.dumps(dict(stamp_s=t,frame_id=n.frame,map_id=1,
            route_stamp=n.route_key,target_link='main',valid=True,occluded=False,front_m=100.,rear_m=150.))))


def test_independent_node_publishes_only_advisor_topics(node):
    n=node
    assert n.count_publishers('/vehicle/control_cmd')==0
    assert n.count_publishers('/planning/local_plan')==0
    assert n.count_publishers('/planning/local_path')==0
    assert n.count_publishers('/safety/status')==0


def test_ready_request_is_route_map_and_scan_bound_and_expires(node):
    n=node
    for t in [1000.,1000.2,1000.4]:feed(n,t);n.tick()
    status=json.loads(n.status.msg.data);intent=json.loads(n.intent.msg.data)
    assert status['state']=='MERGE_READY' and intent['valid']
    assert intent['route_stamp']==n.route_key and intent['map_id']==1
    assert intent['target_link']=='main' and intent['obstacle_stamp_s']==pytest.approx(1000.4)
    assert intent['valid_until_s']==pytest.approx(1000.65)
    assert n.reference_pub.msg.poses and n.target_pub.msg.poses
    n.test_time=1001.;n.tick()
    assert not json.loads(n.intent.msg.data)['valid'] and not n.reference_pub.msg.poses


def test_empty_objects_without_rear_visibility_do_not_authorize_merge(node):
    n=node
    for t in [1000.,1000.2,1000.4]:feed(n,t,coverage=False);n.tick()
    assert json.loads(n.status.msg.data)['state']=='WAIT_PERCEPTION'
    assert not json.loads(n.intent.msg.data)['valid'] and not n.reference_pub.msg.poses


def test_duplicate_object_scans_cannot_confirm(node):
    n=node
    for t in [1000.,1000.2,1000.4]:feed(n,t,object_stamp=1000.);n.tick()
    assert not json.loads(n.intent.msg.data)['valid']


@pytest.mark.parametrize('fault',['map','route','target','stamp','occlusion'])
def test_foreign_stale_or_occluded_coverage_is_rejected(node,fault):
    n=node
    for t in [1000.,1000.2,1000.4]:
        feed(n,t)
        if fault=='map':n.coverage['map_id']=2
        if fault=='route':n.coverage['route_stamp']=[999,0]
        if fault=='target':n.coverage['target_link']='inner'
        if fault=='stamp':n.coverage['stamp_s']-=1.
        if fault=='occlusion':n.coverage['occluded']=True
        n.tick()
    assert not json.loads(n.intent.msg.data)['valid']


def test_route_clear_withdraws_published_reference(node):
    n=node
    for t in [1000.,1000.2,1000.4]:feed(n,t);n.tick()
    assert json.loads(n.intent.msg.data)['valid']
    m=RoutePlan();m.header.frame_id=n.frame;m.header.stamp=stamp(1000.5);m.map_id=1
    n.on_route(m);n.tick()
    assert not json.loads(n.intent.msg.data)['valid'] and not n.reference_pub.msg.poses


def test_invalid_state_does_not_publish_stale_reference(node):
    n=node;feed(n,1000.);n.state.map_id=2;n.tick()
    assert json.loads(n.status.msg.data)['reason']=='STATE_STALE_OR_MISMATCH'
    assert not json.loads(n.intent.msg.data)['valid']
