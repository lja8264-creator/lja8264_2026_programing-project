"""Ordinary lattice departures keep collision input without gaining merge authority."""
import copy,json,time
import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from morai_merge.executor import MergePathExecutor
from morai_merge.execution_bundle import unpack_bundle
from test_coordinator import coordinator,feed
from test_merge_node import Capture


def ordinary_departure(n,*,y=.2,rear=None):
    # The original ramp is y=3.5 and the permitted adjacent lane is y=0.
    # An ordinary avoidance on that lane is 3.3m from the original route.
    n.advisor.sections=[]
    feed(n,1000.1,xy=(40.,y),speed=5.,coverage=False,rear=rear)
    base=copy.deepcopy(n.base);base.status='FOLLOW_LOCAL';base.target_speed_mps=6.
    base.poses=[]
    for x in np.arange(39.75,80.01,.25):
        p=PoseStamped();p.header=base.header;p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.orientation.w=1.
        base.poses.append(p)
    n.on_base(base)


def execute(n):
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state)
        e.queue_execution_bundle(String(data=n.execution_bundle_pub.msg.data));e.tick()
        return copy.deepcopy(e.output.msg),json.loads(e.status_pub.msg.data)
    finally:e.destroy_node()


def test_ordinary_adjacent_lane_avoidance_does_not_lose_canonical_collision_input(coordinator):
    n=coordinator;n.execution_bundle_pub=Capture();ordinary_departure(n);canonical=copy.deepcopy(n.objects);base=copy.deepcopy(n.base)
    n.tick()
    assert n.last_report['state']=='NO_MERGE_AHEAD'
    assert not n.last_intent['valid'] and n.committed is None and not n.merge_zone_active
    assert n.output.msg==base
    assert n.execution_obstacles_pub.msg==canonical
    candidate,occupancy=unpack_bundle(n.execution_bundle_pub.msg.data)
    assert candidate==base and occupancy==canonical
    result,status=execute(n)
    assert result.valid and not result.blocked,status


def test_real_obstacle_still_blocks_ordinary_avoidance(coordinator):
    n=coordinator;n.execution_bundle_pub=Capture();ordinary_departure(n,rear=(40.,0.));n.tick()
    assert n.execution_obstacles_pub.msg==n.objects and n.objects.objects
    result,status=execute(n)
    assert result.blocked and not result.valid,status
    assert 'COLLISION'in str(status)or 'OCCUPIED'in str(status)


def test_body_outside_mapped_road_still_blocks_ordinary_avoidance(coordinator):
    n=coordinator;n.execution_bundle_pub=Capture();ordinary_departure(n,y=-2.);n.tick()
    result,status=execute(n)
    assert result.blocked and not result.valid,status
    assert 'OUTSIDE'in str(status)


@pytest.mark.parametrize('fault',['stale','invalid','map'])
def test_removing_route_distance_stop_preserves_bad_sensor_rejection(coordinator,fault):
    n=coordinator;n.execution_bundle_pub=Capture();ordinary_departure(n)
    if fault=='stale':n.objects_rx=time.monotonic()-1.
    elif fault=='invalid':n.objects.valid=False
    else:n.objects.map_id=2
    n.tick()
    assert not n.execution_obstacles_pub.msg.valid
    result,status=execute(n)
    assert result.blocked and not result.valid,status


@pytest.mark.parametrize('offset',[3.3,8.])
def test_global_distance_alone_does_not_reject_normal_route_progress(coordinator,offset):
    n=coordinator;n.advisor.sections=[]
    result=n.advisor.update(np.array([40.,3.5-offset,0.,5.]),[],None,(1000,100000000),1000.1)
    assert result['state']=='NO_MERGE_AHEAD'and not result['merge_allowed']


def test_existing_seven_metre_committed_merge_guard_is_unchanged(coordinator):
    n=coordinator;n.advisor.sections=[]
    with pytest.raises(ValueError,match='Vehicle outside merge route'):
        n.advisor.update(np.array([40.,11.,0.,5.]),[],None,(1000,100000000),1000.1,allow_departure=True)
