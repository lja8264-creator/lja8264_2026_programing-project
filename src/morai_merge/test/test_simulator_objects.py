import json,math,socket,struct,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from morai_merge.simulator_objects import (ObjectFrame,ObjectReceiver,parse_objects,simulator_scene,
    enumeration_coverage,fuse_gap_objects)
from morai_merge.geometry import Line
from test_coordinator import coordinator,feed
from test_merge_node import Capture


def packet(records=(),stamp=1000.):
    raw=bytearray(2160);raw[:14]=b'#MoraiObjInfo$';struct.pack_into('<I',raw,14,2128)
    sec=int(stamp);struct.pack_into('<II',raw,30,sec,round((stamp-sec)*1e9));raw[-2:]=b'\r\n'
    for i,r in enumerate(records):
        values=[r.get('x',100.),r.get('y',0.),0.,r.get('heading',0.),4.,2.,1.5,.8,2.5,.7,
                r.get('vx',0.)*3.6,r.get('vy',0.)*3.6,0.,0.,0.,0.]
        struct.pack_into('<hh16f',raw,38+i*106,r.get('id',i+1),r.get('kind',1),*values)
        raw[38+i*106+68:38+i*106+72]=b'main'
    return bytes(raw)


def test_actual_received_26r1_empty_frame_is_complete_enumeration():
    raw=(Path(__file__).parent/'fixtures/morai_object_empty_26r1.bin').read_bytes()
    frame=parse_objects(raw,1000_000_000_000)
    assert frame.records==() and frame.source_ns>0
    c=enumeration_coverage(frame,Line([[-200,0,0],[200,0,0]]),[0,0,0,15.],1000.1)
    assert c['front_m']==c['rear_m']==150. and c['valid']
    assert c['source']=='SIMULATOR_NEAREST20_ENUMERATION'


@pytest.mark.parametrize('fault',['short','header','length','tail','timestamp','id','type','nan'])
def test_corrupt_frame_never_means_clear(fault):
    b=bytearray(packet([dict(id=1)]))
    if fault=='short':b=b[:-106]
    if fault=='header':b[0]=0
    if fault=='length':struct.pack_into('<I',b,14,2120)
    if fault=='tail':b[-1]=0
    if fault=='timestamp':struct.pack_into('<I',b,34,10**9)
    if fault=='id':b[144:250]=b[38:144]
    if fault=='type':struct.pack_into('<h',b,40,99)
    if fault=='nan':struct.pack_into('<f',b,42,float('nan'))
    with pytest.raises(ValueError):parse_objects(bytes(b),1000_000_000_000)


def test_zero_id_actor_with_geometry_is_not_mistaken_for_empty_padding():
    frame=parse_objects(packet([dict(id=0,x=20.)]),1000_000_000_000)
    assert len(frame.records)==1 and frame.records[0]['id']==0
    decoded,gap=simulator_scene(frame,1000.,(0,0,0,0))
    assert len(decoded)==len(gap)==1 and decoded[0]['id']==0x40000000


def test_full_twenty_closest_is_not_claimed_global_completeness():
    f=parse_objects(packet([dict(id=i+1,x=100.+i)for i in range(20)]),1000_000_000_000)
    c=enumeration_coverage(f,Line([[-200,0,0],[200,0,0]]),[0,0,0,15.],1000.1)
    assert not c['valid'] and c['saturated'] and c['front_m']==c['rear_m']==0


def test_coordinate_transform_kmh_conversion_age_and_body_extent():
    f=parse_objects(packet([dict(id=7,x=10,y=5,vx=10)]),1000_000_000_000)
    previous=parse_objects(packet([dict(id=7,x=9,y=5,vx=10)],999.9),999_900_000_000)
    decoded,gap=simulator_scene(f,1000.1,(100.,200.,3.,90.),previous)
    o=decoded[0]
    assert np.allclose(o['velocity'],[0,10],atol=1e-6)
    assert np.min(o['polygon'][:,0])==pytest.approx(94.)
    assert np.max(o['polygon'][:,0])==pytest.approx(96.)
    assert np.min(o['polygon'][:,1])==pytest.approx(210.3)
    assert np.max(o['polygon'][:,1])==pytest.approx(214.3)
    assert gap[0]['motion_verified'] and not gap[0]['partial']
    with pytest.raises(ValueError):simulator_scene(f,1000.4,(0.,0.,0.,0.))


def test_accident_static_prop_uses_full_reported_dimensions_and_heading_once():
    prop = [dict(id=14, kind=2, x=10., y=5., heading=90.)]
    current = parse_objects(packet(prop), 1000_000_000_000)
    previous = parse_objects(packet(prop, 999.9), 999_900_000_000)
    def extent(history, accident):
        objects, _ = simulator_scene(current, 1000., (0., 0., 0., 0.), history, accident_props=accident)
        return np.ptp(objects[0]['polygon'], axis=0)
    assert np.allclose(extent(previous, True), [2., 4.])
    assert np.allclose(extent(previous, False), [8., 8.])
    assert np.allclose(extent(None, True), [8., 8.])
    fixed, _ = simulator_scene(current, 1000., (0,0,0,0), previous, accident_props=True)
    assert fixed[0]['velocity_uncertainty'] == pytest.approx(0.)
    assert fixed[0]['extra_padding'] >= .25
    default, _ = simulator_scene(current, 1000., (0,0,0,0), previous)
    assert default[0]['velocity_uncertainty'] >= .25


def test_unique_contained_lidar_track_uses_simulator_motion_but_ambiguity_stays():
    previous=parse_objects(packet([dict(id=1,x=10)],999.9),999_900_000_000)
    _,truth=simulator_scene(parse_objects(packet([dict(id=1,x=10)]),1000_000_000_000),1000.,(0,0,0,0),previous)
    lidar=dict(id=1,polygon=np.array([[9.5,-.4],[10.5,-.4],[10.5,.4],[9.5,.4]]),motion_verified=False,height_m=0.)
    assert fuse_gap_objects([lidar],truth)==truth
    assert len(fuse_gap_objects([lidar],truth+truth))==3
    wide=dict(lidar,polygon=lidar['polygon']+np.array([0,3.]))
    assert fuse_gap_objects([wide],truth)[0]is wide


def test_receiver_original_kernel_stamp_duplicates_clock_reset_and_route_reset():
    r=ObjectReceiver(port=0,peer_port=0);sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        address=r.sock.getsockname();sender.sendto(packet(stamp=1000.),address);r.receive()
        assert len(r.frames)==1 and r.frames[0].receipt_ns>0
        first=r.frames[0].receipt_ns
        sender.sendto(packet(stamp=1000.),address);r.receive()
        assert r.duplicates==1 and r.frames[0].receipt_ns==first
        sender.sendto(packet(stamp=999.),address);r.receive()
        assert r.clock_fault and not r.frames
        r.reset_route();sender.sendto(packet(stamp=999.),address);r.receive()
        sender.sendto(packet(stamp=999.1),address);r.receive()
        assert r.advancing==2 and not r.clock_fault
    finally:r.close();sender.close()


@pytest.fixture
def supplemented(coordinator):
    n=coordinator;n.simulator_enabled=True;n.simulator_feed=ObjectReceiver(port=0,peer_port=0)
    n.simulator_transform=(0.,0.,0.,0.);n.simulator_transform_at=time.monotonic()
    n.simulator_route_ns=1000_000_000_000;n.simulator_pub=Capture();n.lidar_coverage_pub=Capture()
    n._update_simulator_transform=lambda:None
    from dataclasses import replace
    n.policy=replace(n.policy,minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1)
    n.advisor.policy=n.policy
    feed(n,1000.,coverage=False)
    return n


def supplement(n,t,records=()):
    feed(n,t,coverage=False)
    n.simulator_feed.advancing=2
    previous=[dict(r,x=r.get('x',100.)-r.get('vx',0.)*.04,
        y=r.get('y',0.)-r.get('vy',0.)*.04)for r in records]
    n.simulator_feed.frames.append(parse_objects(packet(previous,t-.06),round((t-.06)*1e9)))
    n.simulator_feed.frames.append(parse_objects(packet(records,t-.02),round((t-.02)*1e9)))


def test_empty_simulator_enumeration_fills_lidar_blind_spot_and_commits(supplemented):
    n=supplemented;supplement(n,1000.1);n.tick()
    assert n.committed is not None and n.last_report['merge_allowed'],n.last_report
    assert n.output.msg.valid and n.last_report['simulator_objects']['valid']
    assert n.last_report['gap']['safe']
    assert n.latest_scene['coverage']['source']=='SIMULATOR_NEAREST20_ENUMERATION'


def test_simulator_fast_rear_prevents_merge(supplemented):
    n=supplemented;supplement(n,1000.1,[dict(id=9,x=20.,vx=24.)]);n.tick()
    assert n.committed is None and not n.last_report['merge_allowed']
    assert n.last_report['gap']['rear']['speed_mps']==pytest.approx(24.)
    assert not n.last_report['gap']['safe']


def test_stale_truth_cannot_silently_disappear_even_with_clear_lidar_coverage(supplemented):
    n=supplemented;supplement(n,1000.1);n.tick();assert n.committed
    feed(n,1000.6,coverage=True);n.tick()
    assert n.output.msg.blocked and not n.output.msg.valid
    assert n.last_report['state']=='WAIT_INPUT'


def test_new_route_requires_new_advancing_truth_frames(supplemented):
    n=supplemented;supplement(n,1000.1);n.tick();assert n.committed
    n.on_route(n.route);feed(n,1000.2,coverage=True);n.tick()
    assert n.committed is None and not n.last_intent['valid']
    assert not n.simulator_feed.frames


def test_saturated_simulator_list_keeps_collision_objects_but_withholds_gap(supplemented):
    n=supplemented;supplement(n,1000.1,[dict(id=i+1,x=150.+i)for i in range(20)]);n.tick()
    assert n.committed is None
    assert len(n.latest_scene['objects'])==20
    assert not n.last_report['gap']['safe']
    assert n.latest_scene['coverage']['saturated']


def test_body_velocity_is_verified_from_southbound_displacement():
    previous=parse_objects(packet([dict(id=1,x=0,y=1.,heading=-90.,vx=10.)],999.9),999_900_000_000)
    current=parse_objects(packet([dict(id=1,x=0,y=0.,heading=-90.,vx=10.)]),1000_000_000_000)
    decoded,gap=simulator_scene(current,1000.,(0,0,0,0),previous)
    assert np.allclose(decoded[0]['velocity'],[0,-10],atol=1e-6)
    assert decoded[0]['velocity_frame']=='BODY_ROTATED_VERIFIED' and gap[0]['motion_verified']


def test_new_or_inconsistent_truth_motion_is_not_marked_verified():
    current=parse_objects(packet([dict(id=1,x=10,vx=10.)]),1000_000_000_000)
    assert not simulator_scene(current,1000.,(0,0,0,0))[1][0]['motion_verified']
    previous=parse_objects(packet([dict(id=1,x=10,vx=10.)],999.9),999_900_000_000)
    decoded,gap=simulator_scene(current,1000.,(0,0,0,0),previous)
    assert not gap[0]['motion_verified'] and decoded[0]['partial']
    assert decoded[0]['velocity_frame']=='MOTION_DISAGREEMENT'


def test_small_heading_does_not_reject_a_clearly_verified_enu_vector():
    previous=parse_objects(packet([dict(id=1,x=8.,vx=20.,heading=2.)],999.9),999_900_000_000)
    current=parse_objects(packet([dict(id=1,x=10.,vx=20.,heading=2.)]),1000_000_000_000)
    decoded,gap=simulator_scene(current,1000.,(0,0,0,0),previous)
    assert gap[0]['motion_verified'] and decoded[0]['velocity_frame']=='ENU_VERIFIED'


def test_simulator_constructor_owns_one_private_socket_and_no_vehicle_commands(tmp_path):
    import rclpy
    from morai_merge.coordinator import MergeCoordinator
    from test_merge_core import scene
    m,_,_=scene();(tmp_path/'link_set.json').write_text(json.dumps(list(m.rows.values())))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as probe:
        probe.bind(('127.0.0.1',0));port=probe.getsockname()[1]
    rclpy.init(args=['--ros-args','-p','map_path:='+str(tmp_path),'-p','coverage_source:=external',
        '-p','simulator_objects_enabled:=true','-p',f'simulator_object_port:={port}'])
    n=None
    try:
        n=MergeCoordinator();assert n.simulator_enabled
        assert n.simulator_feed.sock.getsockname()==('127.0.0.1',port)
        for topic in ['/vehicle/control_cmd','/safety/status','/planning/local_plan']:
            assert n.count_publishers(topic)==0
        rclpy.spin_once(n,timeout_sec=.02)
    finally:
        if n:n.destroy_node()
        rclpy.shutdown()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as probe:probe.bind(('127.0.0.1',port))


def test_missing_coordinate_transform_cannot_approve_a_truth_gap(supplemented):
    n=supplemented;supplement(n,1000.1);n.simulator_transform=None;n.tick()
    assert not n.last_intent['valid'] and n.latest_scene is None
    assert n.last_report['reason']=='WAIT_SIMULATOR_COORDINATE_TRANSFORM'


def test_vehicle_axis_order_is_checked_against_physical_wheelbase_metadata():
    raw=bytearray(packet([dict(id=1)]));struct.pack_into('<2f',raw,38+20,2.,4.)
    frame=parse_objects(bytes(raw),1000_000_000_000)
    decoded,_=simulator_scene(frame,1000.,(0,0,0,0))
    assert decoded[0]['size'][:2]==pytest.approx([4.,2.])
    struct.pack_into('<2f',raw,38+20,2.,2.)
    with pytest.raises(ValueError,match='DIMENSIONS'):
        simulator_scene(parse_objects(bytes(raw),1000_000_000_000),1000.,(0,0,0,0))


def test_supplemented_candidate_passes_unchanged_final_executor(supplemented):
    from morai_navigation.local_path_executor import LocalPathExecutor
    n=supplemented;supplement(n,1000.1);n.tick();assert n.committed
    executor=LocalPathExecutor();executor.output=Capture();executor.path_pub=Capture()
    executor.status_pub=Capture();executor.get_clock=n.get_clock
    try:
        executor.on_route(n.route);executor.on_state(n.state);executor.on_objects(n.objects)
        executor.on_candidate(n.output.msg);executor.tick()
        assert executor.output.msg.valid and not executor.output.msg.blocked
    finally:executor.destroy_node()


def test_missed_parameter_poll_keeps_verified_transform_for_same_publisher(supplemented):
    from rclpy.task import Future
    from morai_merge.coordinator import MergeCoordinator
    n=supplemented;supplement(n,1000.1);gid=tuple(range(16));removed=[]
    n.get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name='vehicle_state_publisher',node_namespace='/',endpoint_gid=gid)]
    n.simulator_publisher_gid=gid;n.simulator_transform_query_gid=gid
    pending=Future();n.simulator_transform_future=pending
    n.simulator_transform_query_at=time.monotonic()-4.;n.simulator_transform_at=time.monotonic()-40.
    n.simulator_transform_client=SimpleNamespace(remove_pending_request=removed.append,service_is_ready=lambda:False)
    MergeCoordinator._update_simulator_transform(n)
    assert pending.cancelled() and removed==[pending] and n.simulator_transform==(0.,0.,0.,0.)
    n.tick();assert n.committed is not None and n.output.msg.valid


def test_changed_publisher_invalidates_cached_transform_without_merging(supplemented):
    from morai_merge.coordinator import MergeCoordinator
    n=supplemented;supplement(n,1000.1)
    n.simulator_publisher_gid=tuple(range(16))
    n.get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name='vehicle_state_publisher',node_namespace='/',endpoint_gid=[2]*16)]
    n.simulator_transform_client=SimpleNamespace(service_is_ready=lambda:False)
    MergeCoordinator._update_simulator_transform(n)
    assert n.simulator_transform is None and not n.simulator_feed.frames
    n.tick();assert n.committed is None and not n.last_intent['valid']
    assert n.output.msg.valid and n.output.msg.target_speed_mps>0.


def test_supplemental_input_wait_can_roll_but_lidar_loss_cannot(supplemented):
    n=supplemented;supplement(n,1000.1);n.simulator_transform=None;n.tick()
    assert not n.last_intent['valid'] and n.output.msg.valid and n.output.msg.target_speed_mps>0.
    n.objects=None;n.tick()
    assert n.output.msg.blocked and not n.output.msg.valid


def test_physics_lag_and_repeated_render_positions_do_not_flip_velocity_frame():
    frames=[]
    for i in range(13):
        elapsed=i*.02;y=-10.*.65*(i//2)*.04
        frames.append(parse_objects(packet([dict(id=1,x=0.,y=y,heading=-90.,vx=10.)],1000.+elapsed),round((1000.+elapsed)*1e9)))
    decoded,gap=simulator_scene(frames[-1],1000.34,(0,0,0,0),frames[:-1])
    assert gap[0]['motion_verified'] and decoded[0]['velocity_frame']=='BODY_ROTATED_VERIFIED'
    assert decoded[0]['velocity'][1]==pytest.approx(-10.)
    assert gap[0]['observation_velocity'][1]==pytest.approx(-6.5,abs=.15)


def test_lidar_motion_association_uses_retimed_measured_support_not_padded_box():
    previous=parse_objects(packet([dict(id=1,x=9.,vx=10.)],999.9),999_900_000_000)
    current=parse_objects(packet([dict(id=1,x=10.,vx=10.)]),1000_000_000_000)
    _,truth=simulator_scene(current,1000.1,(0,0,0,0),previous)
    obj=dict(id=5,motion_verified=False,height_m=0.,polygon=np.array([[0,-2],[20,-2],[20,2],[0,2]]),
        observed_points=np.array([[8.5,-.4],[9.5,-.4],[9.5,.4],[8.5,.4]]),observation_stamp_s=999.9)
    assert fuse_gap_objects([obj],truth)==truth
    mixed=dict(obj,observed_points=np.r_[obj['observed_points'],[[30.,0.]]])
    assert fuse_gap_objects([mixed],truth)[0]is mixed
    overpass=dict(obj,height_m=8.)
    assert fuse_gap_objects([overpass],truth)[0]is overpass


def test_ramp_progress_survives_a_supplemental_outage_longer_than_projection_window(supplemented):
    n=supplemented;n.simulator_transform=None
    for i in range(32):
        t=1000.+i*.1;feed(n,t,xy=(40.+1.5*i,3.5),speed=15.,coverage=False);n.tick()
        assert n.output.msg.valid and not n.last_intent['valid']
    n.simulator_transform=(0.,0.,0.,0.)
    t=1003.2;feed(n,t,xy=(88.,3.5),speed=15.,coverage=False)
    n.simulator_feed.advancing=2
    for stamp in [t-.06,t-.02]:n.simulator_feed.frames.append(parse_objects(packet(stamp=stamp),round(stamp*1e9)))
    n.tick()
    assert n.committed is not None and n.output.msg.valid,n.last_report


def test_received_ioniq_body_does_not_union_two_position_references():
    # Current MORAI packet: rear overhang 1.085m; observed rear surface lies
    # near that rear-axle offset, not half the 4.86m model length behind it.
    raw=bytearray(packet([dict(id=3,heading=85.65535)]))
    struct.pack_into('<6f',raw,38+20,4.86,2.123,1.501,.965,2.805,1.085)
    frame=parse_objects(bytes(raw),1000_000_000_000)
    obj=simulator_scene(frame,1000.,(0,0,0,0))[0][0]
    h=math.radians(85.65535);axis=np.array([math.cos(h),math.sin(h)])
    longitudinal=(obj['polygon']-np.array([100.,0.]))@axis
    assert longitudinal.min()==pytest.approx(-1.085,abs=1e-6)
    assert longitudinal.max()==pytest.approx(4.86-1.085,abs=1e-6)
    assert obj['size'][0]==pytest.approx(4.86,abs=1e-6)
    assert obj['extra_padding']>=.25


def test_verified_ioniq_prop_pivot_covers_original_model_colliders():
    raw=bytearray(packet([dict(id=44,kind=2,x=10.,heading=0.)]))
    struct.pack_into('<6f',raw,38+20,4.86,2.12,1.47,0.,0.,0.)
    current=parse_objects(bytes(raw),1000_000_000_000)
    old=bytearray(raw);struct.pack_into('<II',old,30,999,900_000_000)
    previous=parse_objects(bytes(old),999_900_000_000)
    obj=simulator_scene(current,1000.,(0,0,0,0),previous,accident_props=True)[0][0]
    local=obj['polygon']-[10.,0.]
    assert local[:,0].min()==pytest.approx(-1.09,abs=1e-6)
    assert local[:,0].max()==pytest.approx(3.77,abs=1e-6)
    # All active collider AABBs transformed to the original prefab pivot.
    assert local[:,0].min()<=-.95569536 and local[:,0].max()>=3.69381167
    assert local[:,1].min()<=-1.05770078 and local[:,1].max()>=1.05769229
    assert obj['size'][:2]==pytest.approx([4.86,2.12],abs=1e-6)
    assert obj['extra_padding']>=.25


@pytest.mark.parametrize('identifier,heading',[(14,146.2783),(83,0.)])
def test_verified_santafe_prop_uses_catalog_pivot_and_contains_all_colliders(identifier,heading):
    raw=bytearray(packet([dict(id=identifier,kind=2,x=10.,heading=heading)]))
    struct.pack_into('<6f',raw,38+20,4.69,2.2,1.6,0.,0.,0.)
    current=parse_objects(bytes(raw),1000_000_000_000)
    old=bytearray(raw);struct.pack_into('<II',old,30,999,900_000_000)
    previous=parse_objects(bytes(old),999_900_000_000)
    obj=simulator_scene(current,1000.,(0,0,0,0),previous,accident_props=True)[0][0]
    a=math.radians(heading);axes=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    local=(obj['polygon']-[10.,0.])@axes
    assert local[:,0].min()==pytest.approx(-1.06,abs=1e-5)
    assert local[:,0].max()==pytest.approx(3.65,abs=1e-5)
    assert local[:,0].min()<=-1.05977717 and local[:,0].max()>=3.64021625
    assert local[:,1].min()<=-1.09601388 and local[:,1].max()>=1.09654692
    assert obj['size'][:2]==pytest.approx([4.71,2.2],abs=1e-6)
    assert obj['extra_padding']>=.25
