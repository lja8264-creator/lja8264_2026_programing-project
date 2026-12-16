import copy,json,time,socket,threading
import pytest,rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import TrackedObstacles,TrackedObstacle
from geometry_msgs.msg import Point
from morai_merge.live_sources import encode_sources,decode_sources,source_matches
from morai_merge.execution_bundle import pack_bundle
from test_execution_bundle import pair
from test_merge_only_policy import merging
from test_coordinator import coordinator
from test_simulator_objects import supplemented,supplement,packet
from test_merge_node import stamp


def relay(n):
    return String(data=encode_sources(n.simulator_feed.frames,n.route_key,1,n.frame,(0.,0.,0.,0.),1000_000_000_000))


def feed_executor(n,e,canonical=None,truth=None):
    e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg)
    e.live_inputs.put('canonical',canonical if canonical is not None else n.objects)
    e.live_inputs.put('truth',truth if truth is not None else relay(n))


def test_relay_preserves_original_udp_bytes_receipts_and_route(pair):
    n,e=pair;value=decode_sources(relay(n).data)
    assert value['frames'][-1].packet==n.simulator_feed.frames[-1].packet
    assert value['frames'][-1].receipt_ns==n.simulator_feed.frames[-1].receipt_ns
    assert source_matches(value,1000.1,n.route,n.frame)
    assert not source_matches(value,1000.5,n.route,n.frame)
    route=copy.deepcopy(n.route);route.header.stamp.sec-=1
    assert not source_matches(value,1000.1,route,n.frame)


@pytest.mark.parametrize('fault',['schema','bad_packet','old_route_frame','duplicate_source','transform'])
def test_invalid_relay_cannot_be_a_fresh_source(pair,fault):
    n,e=pair;value=json.loads(relay(n).data)
    if fault=='schema':value['schema']=True
    if fault=='bad_packet':value['frames'][-1]['packet']='bad'
    if fault=='old_route_frame':value['frames'][-1]['receipt_ns']=value['bound_since_ns']
    if fault=='duplicate_source':value['frames'][-1]=value['frames'][0]
    if fault=='transform':value['transform']=[0.,float('nan'),0.,0.]
    with pytest.raises(ValueError,match='INVALID_LIVE_MERGE_SOURCE'):decode_sources(json.dumps(value))


def test_fresh_original_sources_keep_checked_world_curve_during_slow_search(pair):
    n,e=pair;feed_executor(n,e)
    e.merge_received_at=time.monotonic()-.4;original=e.merge_received_at;plan_stamp=copy.deepcopy(e.candidate.header.stamp)
    e.tick()
    assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
    assert e.live_scene_active and e.merge_received_at==original
    assert e.candidate.header.stamp==plan_stamp and e.objects.header.stamp==n.objects.header.stamp
    assert e.objects.status.startswith('MERGE_OCCUPANCY_UNION')


def test_freshness_deadlines_still_block_when_original_sources_expire(pair):
    n,e=pair;feed_executor(n,e);e.tick();assert e.output.msg.valid
    n.test_time=1000.5;state=copy.deepcopy(n.state);state.header.stamp=stamp(1000.5);e.queue_state(state)
    e.merge_received_at=time.monotonic()-.4;e.tick()
    assert e.output.msg.blocked and not e.output.msg.valid


def test_new_unmatched_obstacle_is_not_erased_by_fast_source_fusion(pair):
    n,e=pair;canonical=copy.deepcopy(n.objects)
    ob=TrackedObstacle();ob.id=55;ob.source_id=55;ob.pose.position=Point(x=40.,y=3.5,z=1.)
    ob.pose.orientation.w=1.;ob.size.x=ob.size.y=2.;ob.size.z=1.;ob.last_observed_stamp=canonical.header.stamp
    ob.occupied_footprint=[Point(x=x,y=y)for x,y in [(39.,2.5),(41.,2.5),(41.,4.5),(39.,4.5)]]
    canonical.objects.append(ob);feed_executor(n,e,canonical);e.tick()
    assert e.output.msg.blocked and 'CURRENT_BODY_OCCUPIED'in e.output.msg.status
    assert any(o.id==55 for o in e.objects.objects)


def test_old_route_truth_cannot_keep_a_source_heartbeat_alive(pair):
    n,e=pair;encoded=json.loads(relay(n).data);encoded['route'][0]-=1
    feed_executor(n,e,truth=String(data=json.dumps(encoded)));e.merge_received_at=time.monotonic()-.4;e.tick()
    assert e.output.msg.blocked and 'HEARTBEAT_STALE'in e.output.msg.status


def test_real_sensor_relays_run_while_geometry_callback_is_busy(supplemented):
    n=supplemented
    for timer in list(n.timers):timer.cancel()
    n.get_clock=lambda:Node.get_clock(n)
    sender=rclpy.create_node('live_source_sender');watcher=rclpy.create_node('live_source_watcher')
    pub=sender.create_publisher(TrackedObstacles,'/safety/current_obstacles',qos_profile_sensor_data)
    entered=threading.Event();release=threading.Event();received_truth=threading.Event();received_can=threading.Event()
    n.create_timer(.02,lambda:(entered.set(),release.wait(3.)))
    n.create_timer(.02,n.relay_live_sources,callback_group=n.merge_sensor_group)
    watcher.create_subscription(String,'/merge_advisor/raw_object_frames',lambda m:received_truth.set(),qos_profile_sensor_data)
    watcher.create_subscription(TrackedObstacles,'/merge_advisor/canonical_obstacles',lambda m:received_can.set(),qos_profile_sensor_data)
    pool=MultiThreadedExecutor(num_threads=2)
    for node in [n,sender,watcher]:pool.add_node(node)
    spin=threading.Thread(target=pool.spin,daemon=True);spin.start();udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        assert entered.wait(2.)
        until=time.monotonic()+2.
        while time.monotonic()<until and not(received_can.is_set()and received_truth.is_set()):
            now=time.time();udp.sendto(packet([dict(id=7,x=100.+now%1.,vx=2.)],now),n.simulator_feed.sock.getsockname())
            msg=TrackedObstacles();msg.header.frame_id=n.frame;msg.header.stamp=sender.get_clock().now().to_msg();msg.map_id=1;msg.valid=True
            pub.publish(msg);time.sleep(.025)
        assert received_can.is_set()and received_truth.is_set()
        assert not release.is_set()
        assert n.count_publishers('/vehicle/control_cmd')==0
    finally:
        release.set();pool.shutdown(timeout_sec=3.);spin.join(3.);udp.close();sender.destroy_node();watcher.destroy_node()


def test_invalid_new_vehicle_dimensions_cannot_keep_old_scene_drivable(pair):
    import struct
    from morai_merge.simulator_objects import parse_objects
    n,e=pair;frames=[]
    for f in n.simulator_feed.frames:
        raw=bytearray(f.packet);struct.pack_into('<ff',raw,58,10.,10.)
        frames.append(parse_objects(bytes(raw),f.receipt_ns))
    truth=String(data=encode_sources(frames,n.route_key,1,n.frame,(0.,0.,0.,0.),1000_000_000_000))
    feed_executor(n,e,truth=truth);e.tick()
    assert e.output.msg.blocked and 'UNVERIFIED_SIMULATOR_VEHICLE_DIMENSIONS'in e.output.msg.status
    assert e.live_source_error is not None and not e.fresh_source_heartbeat()


def test_new_truth_does_not_renew_an_expired_lidar_scan(pair):
    n,e=pair;old=copy.deepcopy(n.objects)
    supplement(n,1000.7,[dict(id=3,x=91.6,vx=20.)])
    feed_executor(n,e,canonical=old);e.tick()
    assert e.output.msg.blocked and not e.output.msg.valid
    assert e.objects.header.stamp==old.header.stamp


def test_delivery_retry_is_not_spent_on_new_truth_with_the_same_lidar_stamp(pair):
    n,e=pair;feed_executor(n,e);e.tick();assert e.output.msg.valid
    old=e.objects;old_truth=e.live_truth;obstacle_stamp=old.header.stamp.sec+old.header.stamp.nanosec/1e9
    supplement(n,1000.2,[dict(id=3,x=82.,vx=20.)])
    e.live_inputs.put('truth',relay(n))
    assert not e.refresh_proactive_inputs(1000.1,obstacle_stamp)
    assert e.objects is old and e.live_truth is old_truth
    assert any(row[1]=='truth'for row in e.live_inputs.take())


def test_delivery_retry_consumes_a_genuinely_new_lidar_scan(pair):
    n,e=pair;feed_executor(n,e);e.tick();assert e.output.msg.valid
    old=e.objects.header.stamp.sec+e.objects.header.stamp.nanosec/1e9
    supplement(n,1000.2,[dict(id=3,x=82.,vx=20.)])
    e.live_inputs.put('canonical',n.objects);e.live_inputs.put('truth',relay(n))
    assert e.refresh_proactive_inputs(1000.1,old)
    assert e.objects.header.stamp==n.objects.header.stamp


def test_packet_burst_keeps_baseline_for_velocity_estimation(pair):
    from morai_merge.simulator_objects import parse_objects, simulator_scene
    n, _ = pair
    times = [1000.02] + [1000.08+i*.001 for i in range(15)]
    frames = [parse_objects(packet([dict(id=3, x=50.+8.*(t-1000.), vx=8.)], t), round(t*1e9))
              for t in times]
    source = decode_sources(encode_sources(frames, n.route_key, 1, n.frame, (0., 0., 0., 0.), 1000_000_000_000))
    sent = source['frames']
    assert len(sent) <= 12 and sent[-1].packet == frames[-1].packet
    history = [f for f in sent[:-1] if .015 <= (sent[-1].source_ns-f.source_ns)/1e9 <= .3]
    _, tracks = simulator_scene(sent[-1], times[-1]+.01, source['transform'], history)
    assert tracks[0]['motion_verified']


def test_delayed_burst_relays_history_relative_to_newest_packet(supplemented):
    from morai_merge.simulator_objects import parse_objects
    from test_merge_node import Capture
    n = supplemented
    n.test_time = 1001.
    n.truth_relay_pub = Capture()
    times = (1000.65, 1000.81, 1000.812)
    for t in times:
        raw = packet([dict(id=3, x=40.+4.*(t-1000.), vx=4.)], t)
        n.simulator_feed.frames.append(parse_objects(raw, round(t*1e9)))
    n.simulator_feed.advancing = len(times)
    n.relay_live_sources()
    source = decode_sources(n.truth_relay_pub.msg.data)
    assert len(source['frames']) == 3
    assert source_matches(source, n.test_time, n.route, n.frame)
    assert not source_matches(source, n.test_time+.2, n.route, n.frame)
