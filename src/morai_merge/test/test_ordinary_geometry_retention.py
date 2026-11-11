import copy
import pytest
from test_coordinator import coordinator,feed


def test_ordinary_stale_geometry_is_forwarded_without_restamping_only_with_current_inputs(coordinator):
    n=coordinator;n.retain_ordinary_geometry=True;n.advisor.sections=[]
    feed(n,1000.);n.tick();old=copy.deepcopy(n.base)
    feed(n,1001.);n.on_base(old);n.tick()
    assert n.output.msg.valid and not n.output.msg.blocked
    assert n.output.msg.header==old.header and n.output.msg.obstacle_stamp==old.obstacle_stamp
    assert n.execution_obstacles_pub.msg.header.stamp==n.objects.header.stamp
    n.objects.header.stamp.sec-=2;n.tick()
    assert n.output.msg.blocked


@pytest.mark.parametrize('fault',['zone','following','state','objects','route','blocked','merge_status','no_generation'])
def test_retention_cannot_bypass_current_inputs_or_merge_guards(coordinator,fault):
    n=coordinator;n.retain_ordinary_geometry=True;n.advisor.sections=[]
    feed(n,1000.);old=copy.deepcopy(n.base);feed(n,1001.);n.on_base(old)
    report=dict(state='NO_MERGE_AHEAD')
    if fault=='zone':n.merge_zone_active=True
    if fault=='following':n.follow_section=object()
    if fault=='state':n.state.header.stamp.sec-=2
    if fault=='objects':n.objects.header.stamp.sec-=2
    if fault=='route':n.base.route_header.stamp.nanosec+=1
    if fault=='blocked':n.base.blocked=True
    if fault=='merge_status':n.base.status='MERGE_LOCAL'
    if fault=='no_generation':n.base.header.stamp.sec=0;n.base.header.stamp.nanosec=0
    assert not n._retain_ordinary_base(report,n.test_time)


def test_ordinary_geometry_retention_is_not_merge_permission(coordinator):
    n=coordinator;n.retain_ordinary_geometry=True;feed(n,1000.)
    assert not n._retain_ordinary_base(dict(state='APPROACH_MERGE'),1001.)
    assert not n._retain_ordinary_base(dict(state='WAIT_INPUT'),1001.)
