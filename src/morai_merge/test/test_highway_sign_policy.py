import copy,importlib.util,json,math,socket,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,TrackedObstacles
from morai_common.road_speed import HighwaySignConfirmation,road_speed_limit
from morai_merge.coordinator import MergeCoordinator
from morai_merge.executor import MergePathExecutor
from morai_merge.merge_follow import merge_follow_target
from morai_merge.gap import Policy
from morai_merge.rolling_wait import RollingWait
from morai_merge.geometry import Line
from morai_merge.road_speed_node import RoadSpeedModeNode
from morai_navigation.path_tracker import PathTracker
from morai_navigation.lattice_route_planner import LatticeRoutePlanner
from morai_vehicle_interface.vehicle_command_bridge import VehicleCommandBridge
from morai_vehicle_interface.longitudinal_control import SpeedPID
from test_merge_node import Capture,stamp
from test_merge_core import object_at
from test_coordinator import feed


def detection(t,**change):
    item=dict(class_name='speed_110',confidence=.9,box=[200.,100.,230.,135.]);item.update(change)
    return dict(source='LABELING_FINAL_SIGN',image_stamp_s=t,width=640,height=480,detections=[item])


def mode(t=1000.,**change):
    d=dict(stamp_s=t,state_stamp_s=t,input_valid=True,frame_id='mgeo_local',map_id=1,
        mode='HIGHWAY',cruise_kmh=100.,merge_follow_gap_m=23.,confirmed_image_stamp_s=t-.1)
    d.update(change);return String(data=json.dumps(d))


@pytest.mark.parametrize('confidence',[.5,.9])
def test_110_needs_distinct_fresh_frames_and_persists_after_sign_leaves(confidence):
    s=HighwaySignConfirmation()
    assert not s.observe(detection(999.7,confidence=confidence),1000.)
    for _ in range(5):assert not s.observe(detection(999.7,confidence=confidence),1000.)
    assert not s.observe(detection(999.85,confidence=confidence),1000.)
    assert s.observe(detection(1000.,confidence=confidence),1000.)and s.highway
    s.observe(dict(detection(1000.1),detections=[]),1000.1)
    assert s.highway


@pytest.mark.parametrize('fault',['parking','confidence','old','tiny','disjoint','nan'])
def test_bad_or_unstable_signs_do_not_enable_highway(fault):
    s=HighwaySignConfirmation()
    for i,t in enumerate([999.7,999.85,1000.]):
        event=detection(t)
        if fault=='parking':event['detections'][0]['class_name']='parking'
        if fault=='confidence':event['detections'][0]['confidence']=.49
        if fault=='old':event['image_stamp_s']-=2.
        if fault=='tiny':event['detections'][0]['box']=[200.,100.,202.,102.]
        if fault=='nan':event['detections'][0]['confidence']=float('nan')
        if fault=='disjoint':event['detections'][0]['box']=[i*150.,100.,i*150.+30.,135.]
        assert not s.observe(event,1000.)
    assert not s.highway


def test_road_mode_is_map_bound_and_expired_mode_cannot_grant_110():
    state=CmdAndPoseVel();state.status=state.VALID;state.map_id=1;state.header.frame_id='mgeo_local';state.header.stamp=stamp(1000.)
    valid=json.loads(mode().data)
    assert road_speed_limit(valid,1000.,.05,state,60.)==(100.,True)
    for changed in [dict(map_id=2),dict(input_valid=False),dict(stamp_s=998.),dict(confirmed_image_stamp_s=None),dict(merge_follow_gap_m=3.)]:
        assert road_speed_limit(dict(valid,**changed),1000.,.05,state,60.)==(60.,False)
    assert road_speed_limit(valid,1000.,1.,state,60.)==(60.,False)


def test_highway_follow_converges_to_23m_with_existing_pid():
    lane=Line([[-1000.,0.],[10000.,0.]])
    x=40.;speed=30.;lead=x+3.5+2.+40.;gaps=[]
    pid=SpeedPID(kp=1.2,ki=.25,kd=.08,max_accel=2.,max_decel=2.,deceleration_feedforward=True)
    for i in range(800):
        actor=object_at(1,lead,speed=30.,height_m=0.)
        report=merge_follow_target(lane,np.array([x,0.,0.,speed]),[actor],110/3.6,gap_m=23.)
        gaps.append(report['gap_m']);accel=pid.update(report['target_speed_mps'],speed,1000.+i*.1)
        speed=max(0.,speed+accel*.1);x+=speed*.1;lead+=3.
    assert min(gaps)>21. and max(abs(v-23.)for v in gaps[-50:])<.5


def test_highway_rolling_wait_keeps_motion_without_claiming_forecast_permission():
    p=Policy(cruise_mps=110/3.6,maximum_mainline_speed_mps=36.,minimum_gap_m=3.,front_headway_s=0.,rear_headway_s=0.)
    wait=RollingWait();gap=dict(safe=False,traffic=[dict(id=7,lo_m=-50.,hi_m=-43.,speed_mps=36.,sigma_mps=.25,verified=True)])
    speeds=[wait.update(gap,30.,800.,1000.+i*.1,p,600.)for i in range(40)]
    assert min(v['speed_cap_mps']for v in speeds)>=27.
    assert all(v['forecast_only']and 'merge_allowed'not in v for v in speeds)


@pytest.fixture
def highway_nodes(tmp_path):
    rows=[dict(idx='ramp',points=[[0.,3.5,0.],[200.,3.5,0.],[250.,0.,0.]],from_node_idx='a',to_node_idx='join',
        width_start=3.5,width_end=3.5,can_move_left_lane=True,left_lane_change_dst_link_idx='main'),
        dict(idx='main',points=[[-250.,0.,0.],[250.,0.,0.]],from_node_idx='b',to_node_idx='join',width_start=3.5,width_end=3.5),
        dict(idx='out',points=[[250.,0.,0.],[1500.,0.,0.]],from_node_idx='join',to_node_idx='end',width_start=3.5,width_end=3.5)]
    (tmp_path/'link_set.json').write_text(json.dumps(rows))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as probe:probe.bind(('127.0.0.1',0));port=probe.getsockname()[1]
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path),'-p','max_speed_kmh:=60.0',
        '-p','speed_sign_highway_enabled:=true','-p','coverage_source:=external','-p','lattice_enabled:=true',
        '-p','merge_dynamic_policy_enabled:=true','-p','confirm_s:=0.0','-p','confirm_scans:=1',
        '-p','minimum_acceleration_distance_m:=0.0','-p','front_headway_s:=0.0','-p','rear_headway_s:=0.0',
        '-p','minimum_gap_m:=3.0','-p','sign_port:='+str(port)])
    nodes=[]
    try:
        for cls in (RoadSpeedModeNode,MergeCoordinator,MergePathExecutor,PathTracker,VehicleCommandBridge):
            n=cls();nodes.append(n);n.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1000.))
        yield nodes
    finally:
        for n in reversed(nodes):n.destroy_node()
        rclpy.shutdown()


def test_real_sign_udp_to_merge_executor_tracker_and_bridge_110(highway_nodes):
    road,n,e,tracker,bridge=highway_nodes
    state=CmdAndPoseVel();state.header.stamp=stamp(1000.);state.header.frame_id='mgeo_local'
    state.status=state.VALID;state.map_id=1;state.pose.orientation.w=1.;state.pose.position.x=100.;state.pose.position.y=3.5
    state.twist.linear.x=110/3.6
    road.pub=Capture();road.on_state(state)
    # Use actual localhost UDP, the same schema emitted by LABELING_FINAL.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as sender:
        for t in [999.7,999.85,1000.]:sender.sendto(json.dumps(detection(t)).encode(),road.sock.getsockname())
    road.receive();road.tick();assert json.loads(road.pub.msg.data)['mode']=='HIGHWAY'
    route=RoutePlan();route.header=copy.deepcopy(state.header);route.map_id=1;route.link_ids=['ramp','out']
    line=Line([[0.,3.5],[200.,3.5],[250.,0.],[1500.,0.]])
    for xy in line.slice(0.,line.length,step=.5):
        p=PoseStamped();p.header=route.header;p.pose.position.x=float(xy[0]);p.pose.position.y=float(xy[1]);p.pose.orientation.w=1.;route.poses.append(p)
    objects=TrackedObstacles();objects.header=copy.deepcopy(state.header);objects.map_id=1;objects.valid=True
    n.output=Capture();n.control_status=Capture();n.on_route(route);n.on_state(state);n.on_objects(objects)
    n.road_speed.on_mode(road.pub.msg)
    section=n.advisor.sections[0]
    n.on_coverage(String(data=json.dumps(dict(stamp_s=1000.,frame_id=n.frame,map_id=1,route_stamp=n.route_key,
        target_link=section.target_link,valid=True,occluded=False,front_m=200.,rear_m=200.))))
    n.tick()
    assert n.follow_gap==23. and n.output.msg.valid,json.loads(n.control_status.msg.data)
    assert n.output.msg.target_speed_mps==pytest.approx(100/3.6)
    assert 800<len(n.output.msg.poses)<=1000
    e.output=Capture();e.status_pub=Capture();e.on_route(route);e.on_state(state);e.on_objects(n.execution_scene_message)
    e.road_speed.on_mode(road.pub.msg);e.on_candidate(n.output.msg);e.tick()
    assert e.output.msg.valid and 95/3.6<e.output.msg.target_speed_mps<=100/3.6,json.loads(e.status_pub.msg.data)
    assert e.validator.follow_gap_m==23.
    tracker.road_speed.on_mode(road.pub.msg);tracker.on_state(state);tracker.on_route(route);tracker.on_local(e.output.msg);tracker.tick()
    assert tracker.speed==100. and tracker.ready_local()[1]==pytest.approx(e.output.msg.target_speed_mps*3.6)
    bridge.road_speed.on_mode(road.pub.msg);bridge.on_state(state);bridge.tick()
    assert bridge.cfg['max_speed_kmh']==100. and not bridge.cfg['drive_enabled']
    # A straight, long, permitted reference can actually request full cruise;
    # the small connector curvature cap above must still be respected.
    straight=copy.deepcopy(n.output.msg);straight.status='MERGE_LOCAL_FOLLOW'
    straight_state=copy.deepcopy(state);straight_state.pose.position.y=0.
    for i,p in enumerate(straight.poses):
        p.pose.position.x=100.+i*.5;p.pose.position.y=0.;p.pose.orientation.z=0.;p.pose.orientation.w=1.
    e.on_state(straight_state);e.on_candidate(straight);e.tick()
    assert e.output.msg.valid and e.output.msg.target_speed_mps==pytest.approx(100/3.6),json.loads(e.status_pub.msg.data)
    # Actual post-merge coordinator output uses the 23 m target rather than
    # the normal-road 3 m target or a static-obstacle stop.
    n.on_route(route);n.follow_section=n.advisor.sections[0];n.follow_reference=n.advisor.route
    feed(n,1000.,xy=(400.,0.),speed=100/3.6,coverage=False,rear=(428.5,100/3.6))
    # The production road-mode node periodically republishes its confirmed mode.
    # The multi-node harness uses frozen ROS time and runs no subscription timers.
    n.road_speed.on_mode(road.pub.msg)
    n.tick()
    assert n.output.msg.valid and n.output.msg.status=='MERGE_FOLLOW_GLOBAL',json.loads(n.control_status.msg.data)
    assert n.follow_report['target_gap_m']==23. and n.follow_report['gap_m']==pytest.approx(23.,abs=.3)
    assert n.output.msg.target_speed_mps==pytest.approx(100/3.6,abs=.3)


def test_labeling_sender_refuses_old_camera_frames():
    path=Path(__file__).resolve().parents[3]/'external/MORAI_LABELING_FINAL/sign_output.py'
    spec=importlib.util.spec_from_file_location('sign_output_test',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as sink:
        sink.bind(('127.0.0.1',0));sink.settimeout(.1);sender=module.SignOutput(sink.getsockname()[1])
        try:
            assert not sender.publish([],time.time()-1.,640,480)
            with pytest.raises(socket.timeout):sink.recvfrom(65535)
            assert sender.publish(detection(1000.)['detections'],time.time(),640,480)
            event=json.loads(sink.recvfrom(65535)[0]);assert event['source']=='LABELING_FINAL_SIGN'
        finally:sender.close()


def test_ordinary_highway_lattice_has_enough_reference_for_110(highway_nodes):
    road,*_=highway_nodes
    n=LatticeRoutePlanner();n.get_clock=road.get_clock;n.output=Capture()
    try:
        state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=stamp(1000.)
        state.status=state.VALID;state.map_id=1;state.pose.orientation.w=1.;state.twist.linear.x=110/3.6
        route=RoutePlan();route.header=copy.deepcopy(state.header);route.map_id=1;route.link_ids=['main','out']
        for x in np.arange(-200.,1500.1,.5):
            p=PoseStamped();p.header=route.header;p.pose.position.x=float(x);p.pose.orientation.w=1.;route.poses.append(p)
        objects=TrackedObstacles();objects.header=copy.deepcopy(state.header);objects.map_id=1;objects.valid=True
        n.on_state(state);n.on_route(route);n.on_obstacles(objects);n.road_speed.on_mode(mode());n.tick()
        assert n.cfg.maximum_horizon_m==450. and n.cfg.step==.5
        assert n.output.msg.valid and n.output.msg.target_speed_mps==pytest.approx(100/3.6),n.output.msg.status
        assert 800<len(n.output.msg.poses)<=1000
        # Loss of the mode heartbeat returns to normal cruise. An old high
        # target cannot remain authorized just because its geometry was valid.
        n.road_speed.on_mode(mode(998.));n.tick()
        assert n.cfg.maximum_horizon_m==35. and n.output.msg.target_speed_mps<=60/3.6
    finally:n.destroy_node()


@pytest.mark.parametrize('change',['map','teleport'])
def test_road_context_resets_on_map_change_or_vehicle_reposition(highway_nodes,change):
    road,*_=highway_nodes
    state=CmdAndPoseVel();state.status=state.VALID;state.map_id=1;state.header.frame_id='mgeo_local';state.header.stamp=stamp(1000.)
    road.on_state(state)
    for t in [999.7,999.85,1000.]:road.sign.observe(detection(t),1000.)
    assert road.sign.highway
    new=copy.deepcopy(state);new.header.stamp=stamp(1000.1)
    if change=='map':new.map_id=2
    else:new.pose.position.x=100.
    road.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1000.1));road.on_state(new)
    assert not road.sign.highway
    for t in [999.7,999.85,1000.]:assert not road.sign.observe(detection(t),1000.1)
