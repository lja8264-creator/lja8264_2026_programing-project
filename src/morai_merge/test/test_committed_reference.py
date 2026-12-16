import copy,json,math,time,base64,gzip
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import RoutePlan,CmdAndPoseVel
from morai_navigation.committed_reference import decode_reference,digest,route_key
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.lattice_inspection import InspectionConfig
from morai_navigation.lattice_route_planner import LatticeRoutePlanner
from morai_merge.coordinator import MergeCoordinator
from morai_merge.executor import MergePathExecutor
from morai_merge.reference_update import build_reference
from morai_merge.map_sections import MergeMap
from morai_merge.geometry import Line
from test_merge_core import scene
from test_coordinator import feed
from test_merge_node import stamp


class Capture:
    def __init__(self):self.messages=[]
    def publish(self,m):self.msg=m;self.messages.append(m)


@pytest.fixture
def connected(tmp_path):
    m,line,_=scene();rows=list(m.rows.values())
    rows[0].update(can_move_left_lane=True,left_lane_change_dst_link_idx='main')
    rows[1].update(can_move_right_lane=True,right_lane_change_dst_link_idx='ramp')
    (tmp_path/'link_set.json').write_text(json.dumps(rows))
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path),'-p','coverage_source:=external',
        '-p','max_speed_kmh:=60.0','-p','merge_dynamic_policy_enabled:=true',
        '-p','merge_rear_corridor_yield_enabled:=true','-p','merge_global_reference_enabled:=true',
        '-p','committed_reference_enabled:=true','-p','confirm_s:=0.0','-p','confirm_scans:=1',
        '-p','minimum_acceleration_distance_m:=0.0','-p','guard_preview_enabled:=false',
        '-p','minimum_horizon_m:=100.0','-p','maximum_horizon_m:=100.0','-p','fixed_cruise_speed:=true'])
    nodes=[]
    try:
        n=MergeCoordinator();nodes.append(n)
        p=LatticeRoutePlanner();nodes.append(p)
        e=MergePathExecutor();nodes.append(e)
        n.test_time=1000.1
        for node in nodes:node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=n.test_time))
        for name in ['output','status','intent','target_pub','reference_pub','control_status',
                'execution_obstacles_pub','candidate_markers_pub','candidate_status_pub','reference_update_pub']:
            setattr(n,name,Capture())
        p.output=Capture();p.selection_pub=Capture();p.reference_status_pub=Capture();p.active_reference_pub=Capture()
        e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.reference_status_pub=Capture()
        route=RoutePlan();route.header.frame_id=n.frame;route.header.stamp=stamp(1000.);route.map_id=1;route.link_ids=['ramp','out']
        for point in line.slice(0.,line.length,step=.5):
            q=PoseStamped();q.header=route.header;q.pose.position.x=float(point[0]);q.pose.position.y=float(point[1]);q.pose.orientation.w=1.;route.poses.append(q)
        for node in nodes:node.on_route(route)
        feed(n,1000.1);n.tick()
        assert n.committed is not None and n.output.msg.valid,json.loads(n.control_status.msg.data)
        n.reference_future.result(timeout=5.)
        n.update_committed_reference(1000.1,n.output.msg)
        assert n.committed.get('reference_id'),n.reference_error
        yield n,p,e
    finally:
        for node in reversed(nodes):node.destroy_node()
        rclpy.shutdown()


def install_reference(n,p,e):
    packet=n.reference_update_pub.msg
    p.reference_inbox.put(packet);p.consume_committed_reference()
    e.reference_inbox.put(packet);e.consume_committed_reference()
    n.on_reference_ack(e.reference_status_pub.msg,'executor')


def planner_step(n,p,e,t,xy,yaw=0.):
    feed(n,t,xy=xy,yaw=yaw,speed=15.)
    p.on_state(n.state);p.on_obstacles(n.objects);p.tick()
    assert p.output.msg.valid,json.loads(p.selection_pub.msg.data)
    n.on_base(p.output.msg);n.on_reference_ack(p.reference_status_pub.msg,'planner')
    e.reference_ack_at=0.;e.execution_diagnostics();n.on_reference_ack(e.reference_status_pub.msg,'executor')


def test_update_changes_both_references_without_resetting_route_or_execution(connected):
    n,p,e=connected;original_route=n.route;curve=n.committed['path'];xy=curve['xy'].copy()
    e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg);e.tick()
    assert e.output.msg.valid and e.geometry is not None,json.loads(e.status_pub.msg.data)
    geometry=e.geometry;last=e.last_validated
    install_reference(n,p,e)
    assert p.reference_id==e.reference_id==n.committed['reference_id']
    assert p.route is original_route and e.route is original_route
    assert e.geometry is geometry and e.last_validated is last
    assert n.committed['path']is curve and np.array_equal(curve['xy'],xy)
    assert np.array_equal(p.reference,e.validator.reference)
    assert np.array_equal(p.reference[-1],[original_route.poses[-1].pose.position.x,original_route.poses[-1].pose.position.y])
    assert len(n.reference_update_pub.messages)==1
    assert p.selector.mode=='FOLLOW_GLOBAL'and p.selector.pass_station is None


def test_handoff_is_once_on_the_new_mainline_even_before_original_ramp_converges(connected):
    n,p,e=connected;install_reference(n,p,e);curve=n.committed['path'];original=curve['xy'].copy()
    for i,x in enumerate((60.,80.,100.)):
        k=int(np.argmin(abs(curve['xy'][:,0]-x)));pose=curve['xy'][k];yaw=curve['yaw'][k]
        planner_step(n,p,e,1001.5+i*1.4,pose,yaw);n.tick()
        assert n.output.msg.valid and not n.output.msg.blocked,json.loads(n.control_status.msg.data)
    assert n.advisor.route.project([100.,0.]).distance>3.
    assert n.committed is None and n.follow_section is not None,json.loads(n.control_status.msg.data)
    assert np.array_equal(curve['xy'],original)and len(n.completed_reference_merges)==1
    for i,x in enumerate((110.,120.)):
        planner_step(n,p,e,1006.+i,(x,0.));n.tick()
        assert n.output.msg.valid and n.committed is None,json.loads(n.control_status.msg.data)
    assert len(n.reference_update_pub.messages)==1
    assert p.selection_pub.msg.data.find('RETURN_PATH_CONFIRMATION')<0


def test_duplicate_or_unsafe_updates_leave_current_reference_and_path_intact(connected):
    n,p,e=connected;install_reference(n,p,e);selector=p.selector;reference=e.validator.reference
    packet=n.reference_update_pub.msg
    p.reference_inbox.put(packet);p.consume_committed_reference()
    assert p.selector is selector
    data=json.loads(packet.data);data['prefix'][5][1]=50.;data['generation']=2
    data['id']=digest({k:v for k,v in data.items()if k!='id'});bad=String(data=json.dumps(data))
    p.reference_inbox.put(bad);p.consume_committed_reference();e.reference_inbox.put(bad);e.consume_committed_reference()
    assert p.selector is selector and e.validator.reference is reference
    assert p.reference_revision==e.reference_revision==1


def test_changed_destination_or_route_is_rejected(connected):
    n,p,e=connected;raw=n.reference_update_pub.msg.data
    changed=copy.deepcopy(n.route);changed.poses[-1].pose.position.x+=1.
    with pytest.raises(ValueError,match='REFERENCE_ROUTE_MISMATCH'):
        decode_reference(raw,changed,p.selector.road,p.cfg,1000.1)
    data=json.loads(raw);data['goal'][0]+=1.;data['id']=digest({k:v for k,v in data.items()if k!='id'})
    with pytest.raises(ValueError,match='REFERENCE_DESTINATION_CHANGED'):
        decode_reference(json.dumps(data),n.route,p.selector.road,p.cfg,1000.1)


def test_missing_executor_ack_keeps_the_committed_curve_driving(connected):
    n,p,e=connected;curve=n.committed['path'];p.reference_inbox.put(n.reference_update_pub.msg);p.consume_committed_reference()
    for i,x in enumerate((60.,80.,100.)):
        k=int(np.argmin(abs(curve['xy'][:,0]-x)));pose=curve['xy'][k];yaw=curve['yaw'][k]
        feed(n,1001.5+i*1.4,xy=pose,yaw=yaw,speed=15.)
        p.on_state(n.state);p.on_obstacles(n.objects);p.tick();n.on_base(p.output.msg)
        n.on_reference_ack(p.reference_status_pub.msg,'planner');n.tick()
        assert n.committed is not None and n.output.msg.valid and n.output.msg.target_speed_mps>0.
    assert n.committed['path']is curve


def test_rejected_global_handoff_keeps_the_checked_local_curve(connected,monkeypatch):
    n,p,e=connected;install_reference(n,p,e);curve=n.committed['path']
    for i,x in enumerate((60.,80.)):
        k=int(np.argmin(abs(curve['xy'][:,0]-x)))
        planner_step(n,p,e,1001.5+i*1.4,curve['xy'][k],curve['yaw'][k]);n.tick()
    k=int(np.argmin(abs(curve['xy'][:,0]-100.)))
    planner_step(n,p,e,1004.3,curve['xy'][k],curve['yaw'][k])
    monkeypatch.setattr(n,'_follow_plan',lambda now:n._blocked('TEST_REJECTED_JOIN',now))
    n.tick()
    assert n.output.msg.valid and n.output.msg.target_speed_mps>0.
    assert n.committed['path']is curve and not n.completed_reference_merges
    assert json.loads(n.control_status.msg.data)['phase']=='WAIT_VALIDATED_REFERENCE_HANDOFF'


def test_known_obstacle_on_reference_join_does_not_grant_an_update(connected):
    from test_merge_core import object_at
    n,p,e=connected;curve=n.committed['path'];saved=curve['xy'].copy()
    with pytest.raises(ValueError,match='REFERENCE_JOIN_REJECTED: FULL_BODY_COLLISION'):
        build_reference(n.route,curve,n.committed['section'],n.latest_scene['pose'],
            [object_at(99,210.,speed=0.,size=np.array([4.,2.,1.5]))],n.validator.road,copy.deepcopy(n.cfg),15.,1000.1,2,True)
    assert np.array_equal(curve['xy'],saved)
    assert len(n.reference_update_pub.messages)==1


def test_obstacle_on_the_already_passed_prefix_does_not_block_reference_update(connected):
    from test_merge_core import object_at
    n,p,e=connected;curve=n.committed['path'];i=int(np.argmin(abs(curve['xy'][:,0]-80.)))
    pose=np.r_[curve['xy'][i],curve['yaw'][i],15.]
    result=build_reference(n.route,curve,n.committed['section'],pose,[object_at(99,50.,y=3.3,speed=0.,size=np.array([4.,2.,1.5]))],
        n.validator.road,copy.deepcopy(n.cfg),15.,1002.9,2,True)
    assert result['data']['generation']==2


def test_recorded_katri_merge_splice_preserves_goal_and_fixed_curve():
    fixture=Path(__file__).parent/'fixtures/committed_entry_20261111.json.gz'
    d=json.loads(gzip.decompress(fixture.read_bytes()))
    from vehicle_state_interface_msgs.msg import LocalPlan
    route=deserialize_message(base64.b64decode(d['route']),RoutePlan);plan=deserialize_message(base64.b64decode(d['plan']),LocalPlan)
    state=deserialize_message(base64.b64decode(d['state']),CmdAndPoseVel)
    root=Path(__file__).resolve().parents[3];rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    m=MergeMap(rows);m.downstream_preview=500.;original=Line([[p.pose.position.x,p.pose.position.y]for p in route.poses])
    section=next(s for s in m.sections(original,list(route.link_ids))if s.ramp_link=='A219BS010303')
    path=dict(xy=np.array([[p.pose.position.x,p.pose.position.y]for p in plan.poses]),
        yaw=np.unwrap([2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)for p in plan.poses]),terminal=plan.terminal)
    saved=copy.deepcopy(path);pose=np.array([state.pose.position.x,state.pose.position.y,
        2*math.atan2(state.pose.orientation.z,state.pose.orientation.w),state.twist.linear.x])
    result=build_reference(route,path,section,pose,[],LatticeRoad(rows,list(route.link_ids),True),
        InspectionConfig(step=.5),20.,d['now'],1,True)
    assert np.array_equal(result['data']['xy'][-1],original.points[-1,:2])
    assert np.array_equal(path['xy'],saved['xy'])and np.array_equal(path['yaw'],saved['yaw'])


def test_mainline_replan_has_no_old_route_tail():
    from morai_merge.avoidance_reference import AvoidanceRouter
    fixture=Path(__file__).parent/'fixtures/committed_entry_20261111.json.gz'
    d=json.loads(gzip.decompress(fixture.read_bytes()))
    route=deserialize_message(base64.b64decode(d['route']),RoutePlan)
    directory=Path(__file__).resolve().parents[3]/'src/morai_navigation/maps/katri'
    rows=json.loads((directory/'link_set.json').read_text())
    graph=MergeMap(rows)
    original=Line([[p.pose.position.x,p.pose.position.y] for p in route.poses])
    section=next(s for s in graph.sections(original,list(route.link_ids)) if s.ramp_link=='A219BS010303')
    road=LatticeRoad(rows,list(route.link_ids),True)
    router=AvoidanceRouter(directory)
    for y in (1720.,1650.,1600.):
        at=section.target.project([201.,y])
        pose=np.r_[section.target.at(at.station)[:2],at.heading,22.]
        result=router.from_mainline(route,section,pose,[],road,InspectionConfig(step=.5),d['now'],1,graph,None)
        data=result['data']
        assert data['merge_key']=='mainline:'+section.key
        assert section.ramp_link not in data['links']
        assert np.array_equal(data['xy'][0],pose[:2])
        assert np.array_equal(data['xy'][-1],original.points[-1,:2])
        assert len(data['xy'])==len(data['prefix'])
        assert np.allclose(result['advisor'].route.points[:,:2],data['xy'])
