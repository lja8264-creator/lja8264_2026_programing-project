"""Commit the selected bypass and a body-clear return without a new map route."""
import numpy as np
import pytest
from morai_navigation.lattice_geometry import frenet_curve
from morai_navigation.lattice_inspection import resample_curve
from morai_merge.obstacle_end_reference import build_obstacle_end_reference
from morai_merge.avoidance_reference import validate_reference
from test_avoidance_reference import lanes


def scene(s):
    samples=np.arange(0.,60.25,.25);base=np.c_[samples,np.zeros(len(samples))]
    xy=frenet_curve(samples,base,np.zeros(len(samples)),0.,0.,3.5,16.)
    xy,yaw,_=resample_curve(xy,.25);i=int(np.argmin(abs(xy[:,0]-8.)))
    pose=np.r_[xy[i],yaw[i],3.]
    obj=dict(id=7,center=np.array([25.,0.,1.]),size=np.array([4.,1.8,1.5]),yaw=0.,
        polygon=np.array([[23.,-.9],[27.,-.9],[27.,.9],[23.,.9]]))
    return dict(xy=xy,yaw=yaw),pose,obj


def test_reference_is_created_before_lane_change_finishes_and_returns_after_object(lanes):
    s=lanes;selected,pose,obj=scene(s)
    assert pose[1]<3. and abs(pose[2])>.15  # old lane-center gate would reject this
    result=build_obstacle_end_reference(s.route,selected,pose,[obj],s.road,s.cfg,1001.,1)
    assert result['blocker_ids']==[7]
    assert result['body_clear_station_m']>=27.+s.cfg.rear+s.cfg.margin
    assert result['body_clear_station_m']<=result['rejoin_start_station_m']<=result['body_clear_station_m']+6.5
    assert result['rejoin_end_station_m']>result['rejoin_start_station_m']
    data=result['data'];assert data['merge_key']=='avoidance:obstacle_end'
    np.testing.assert_array_equal(data['xy'][-1],[250.,0.])
    # Original destination tail is preserved, with no new graph links required.
    assert data['links']==['old']
    assert np.max(abs(data['xy'][data['xy'][:,0]>result['resume_station_m']+1.,1]))<1e-8
    validate_reference(data,pose,[obj],s.road,s.cfg)
    # A later pose can use the SAME committed reference and its full original tail.
    validate_reference(data,np.array([55.,0.,0.,3.]),[],s.road,s.cfg)


def test_separate_distant_obstacle_does_not_delay_current_return(lanes):
    s=lanes;selected,pose,obj=scene(s)
    far=dict(id=8,center=np.array([100.,0.,1.]),size=np.array([4.,1.8,1.5]),yaw=0.)
    result=build_obstacle_end_reference(s.route,selected,pose,[obj,far],s.road,s.cfg,1001.,1)
    assert result['blocker_ids']==[7] and result['rejoin_end_station_m']<70.


def test_join_cannot_ignore_occupied_return_corridor(lanes):
    s=lanes;selected,pose,obj=scene(s)
    # A broad lateral obstruction occupies every attempted return beyond this car.
    wall=dict(id=9,center=np.array([44.,2.,1.]),size=np.array([16.,10.,2.]),yaw=0.)
    with pytest.raises(ValueError):
        build_obstacle_end_reference(s.route,selected,pose,[obj,wall],s.road,s.cfg,1001.,1)


def test_reference_uses_configured_body_margin_in_narrow_existing_corridor(lanes):
    s=lanes;selected,pose,obj=scene(s)
    wall=dict(id=10,center=np.array([35.,5.4,1.]),size=np.array([60.,.2,2.]),yaw=0.,
        polygon=np.array([[5.,5.3],[65.,5.3],[65.,5.5],[5.,5.5]]))
    result=build_obstacle_end_reference(s.route,selected,pose,[obj,wall],s.road,s.cfg,1001.,1)
    validate_reference(result['data'],pose,[obj,wall],s.road,s.cfg)
    assert s.cfg.margin==.25


def test_untrackable_old_tail_is_conditioned_before_reference_handoff(lanes):
    from morai_navigation.lattice_inspection import resample_curve
    from morai_navigation.turn_connector import bounded_curvature
    s=lanes;selected,pose,obj=scene(s)
    for p in s.route.poses:
        u=np.clip((p.pose.position.x-70.)/5.,0.,1.)
        p.pose.position.y=float(3.5*(10*u**3-15*u**4+6*u**5))
    result=build_obstacle_end_reference(s.route,selected,pose,[obj],s.road,s.cfg,1001.,1)
    assert result['continuation_conditioned']
    xy,yaw,_=resample_curve(result['data']['xy'],s.cfg.step)
    assert bounded_curvature(xy,yaw,s.cfg.max_curvature)
    np.testing.assert_array_equal(xy[-1],[250.,3.5])
    validate_reference(result['data'],pose,[obj],s.road,s.cfg)


def test_unobserved_blocker_does_not_invent_an_endpoint(lanes):
    s=lanes;selected,pose,_=scene(s)
    with pytest.raises(ValueError,match='WAIT_OBSERVED_ROUTE_BLOCKER'):
        build_obstacle_end_reference(s.route,selected,pose,[],s.road,s.cfg,1001.,1)


@pytest.mark.parametrize('source_mode',['FOLLOW_LOCAL','FOLLOW_GLOBAL'])
def test_rejoin_update_reaches_both_consumers_before_full_lane_alignment(lanes,source_mode):
    import math,rclpy
    from types import SimpleNamespace
    from rclpy.time import Time
    from geometry_msgs.msg import Point,PoseStamped
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel,TrackedObstacles,TrackedObstacle,LocalPlan
    from morai_merge.coordinator import MergeCoordinator
    from morai_merge.executor import MergePathExecutor
    from morai_navigation.lattice_route_planner import LatticeRoutePlanner
    class Capture:
        def __init__(self):self.messages=[]
        def publish(self,msg):self.messages.append(msg);self.msg=msg
    s=lanes;selected,pose,obj=scene(s);nodes=[]
    rclpy.init(args=['--ros-args','-p','map_path:='+str(s.router.map_path),'-p','coverage_source:=external',
        '-p','merge_global_reference_enabled:=true','-p','avoidance_global_replan_enabled:=true',
        '-p','avoidance_obstacle_end_rejoin_enabled:=true','-p','immediate_obstructed_path_switch_enabled:=true',
        '-p','committed_reference_enabled:=true','-p','retain_ordinary_lattice_geometry:=true',
        '-p','guard_preview_enabled:=false','-p','fixed_cruise_speed:=true'])
    try:
        n=MergeCoordinator();nodes.append(n);p=LatticeRoutePlanner();nodes.append(p);e=MergePathExecutor();nodes.append(e)
        for node in nodes:
            node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1001.))
            node.on_route(s.route)
        n.reference_update_pub=Capture()
        p.output=Capture();p.selection_pub=Capture();p.reference_status_pub=Capture();p.active_reference_pub=Capture()
        e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.reference_status_pub=Capture()
        state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=Time(seconds=1001.).to_msg()
        state.status=state.VALID;state.map_id=1;state.pose.position.x=float(pose[0]);state.pose.position.y=float(pose[1])
        state.pose.orientation.z=math.sin(pose[2]/2);state.pose.orientation.w=math.cos(pose[2]/2);state.twist.linear.x=3.
        n.on_state(state)
        obs=TrackedObstacles();obs.header=state.header;obs.valid=True;obs.map_id=1
        o=TrackedObstacle();o.id=7;o.pose.position.x=25.;o.pose.position.z=1.;o.pose.orientation.w=1.
        o.size.x=4.;o.size.y=1.8;o.size.z=1.5;o.last_observed_stamp=state.header.stamp
        for x,y in obj['polygon']:
            v=Point();v.x=float(x);v.y=float(y);o.occupied_footprint.append(v)
        obs.objects.append(o);n.on_objects(obs)
        msg=LocalPlan();msg.header=state.header;msg.route_header=s.route.header;msg.map_id=1
        msg.obstacle_stamp=state.header.stamp;msg.status=source_mode;msg.valid=True;msg.blocked=False;msg.target_speed_mps=5.
        for xy,yaw in zip(selected['xy'],selected['yaw']):
            q=PoseStamped();q.pose.position.x=float(xy[0]);q.pose.position.y=float(xy[1])
            q.pose.orientation.z=math.sin(yaw/2);q.pose.orientation.w=math.cos(yaw/2);msg.poses.append(q)
        report=dict(state='NO_MERGE_AHEAD')
        n.update_avoidance_reference(1001.,msg,report)
        n.avoidance_future.result(timeout=5.);n.update_avoidance_reference(1001.,msg,report)
        assert n.avoidance_reference_audit['state']=='PUBLISHED',n.avoidance_reference_audit
        packet=n.reference_update_pub.msg
        p.reference_inbox.put(packet);p.consume_committed_reference()
        e.reference_inbox.put(packet);e.consume_committed_reference()
        assert p.reference_id==e.reference_id==n.reference_active['id']
        assert p.route is s.route and e.route is s.route
        p.on_state(state);p.on_obstacles(obs);p.tick()
        assert p.output.msg.valid and not p.output.msg.blocked,p.output.msg.status
        assert p.output.msg.status=='FOLLOW_GLOBAL' and p.output.msg.target_speed_mps>0.
        e.on_state(state);e.on_objects(obs);e.on_candidate(p.output.msg);e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,e.status_pub.msg.data
        n.on_reference_ack(p.reference_status_pub.msg,'planner')
        n.update_avoidance_reference(1001.,p.output.msg,report)
        assert len(n.reference_update_pub.messages)==1
    finally:
        for node in reversed(nodes):node.destroy_node()
        rclpy.shutdown()


def test_recorded_katri_scene_no_longer_requires_unpermitted_graph_links():
    import base64,gzip,json,math
    from pathlib import Path
    from rclpy.serialization import deserialize_message
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,TrackedObstacles,LocalPlan
    from morai_common.occupancy import decode_occupancy,stamp_seconds
    from morai_navigation.lattice_road import LatticeRoad
    from morai_navigation.lattice_inspection import InspectionConfig
    saved=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/obstacle_end_rejoin_20261117.json.gz').read_bytes()))
    msgs={k:deserialize_message(base64.b64decode(saved[k]),t)for k,t in
        [('state',CmdAndPoseVel),('route',RoutePlan),('objects',TrackedObstacles),('plan',LocalPlan)]}
    s=msgs['state'];q=s.pose.orientation
    pose=np.array([s.pose.position.x,s.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),s.twist.linear.x])
    now=max(stamp_seconds(s.header.stamp),stamp_seconds(msgs['objects'].header.stamp))+.01
    objects,_=decode_occupancy(msgs['objects'],now,'mgeo_local',s.map_id,.5)
    xy=np.array([[p.pose.position.x,p.pose.position.y]for p in msgs['plan'].poses])
    yaw=np.unwrap(np.arctan2(np.gradient(xy[:,1]),np.gradient(xy[:,0])))
    root=Path(__file__).resolve().parents[3]
    rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    road=LatticeRoad(rows,list(msgs['route'].link_ids),True,cache_static_geometry=True);cfg=InspectionConfig()
    result=build_obstacle_end_reference(msgs['route'],dict(xy=xy,yaw=yaw),pose,objects,road,cfg,now,1)
    assert result['rejoin_start_station_m']>=result['body_clear_station_m']
    assert result['rejoin_start_station_m']-result['body_clear_station_m']<cfg.front+cfg.rear
    assert result['rejoin_end_station_m']>result['rejoin_start_station_m']
    assert result['data']['links']==list(msgs['route'].link_ids)
    validate_reference(result['data'],pose,objects,road,cfg)
    # No later local window may inherit the old tail's steering-limit trap.
    from morai_navigation.local_route_core import LocalRouteSelector
    core=LocalRouteSelector(result['data']['xy'],road,cfg)
    for station in np.arange(0.,core.arc[-1]-3.,2.):
        window=core.global_window(float(station),min(35.,core.arc[-1]-station))
        current=np.r_[window['xy'][0],window['yaw'][0],3.]
        assert core.validate(window,current,[])==(True,'VALIDATED')


def test_avoidance_rejoins_replanned_mainline_instead_of_discarded_route(lanes):
    selected,pose,obj=scene(lanes)
    x=np.arange(0.,250.1,.5)
    y=np.where((x>=100.)&(x<=200.),.6*np.sin(np.pi*(x-100.)/100.)**2,0.)
    active=dict(xy=np.c_[x,y],links=['old'])
    result=build_obstacle_end_reference(lanes.route,selected,pose,[obj],lanes.road,
                                       lanes.cfg,1001.,2,active=active)
    xy=result['data']['xy']
    assert xy[np.argmin(abs(xy[:,0]-150.)),1] > .5
    np.testing.assert_array_equal(xy[-1],[250.,0.])
