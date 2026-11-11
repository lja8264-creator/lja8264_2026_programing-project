"""Inputs arriving during planning cannot revoke checked ordinary geometry."""
import copy,json,time
from types import SimpleNamespace
import pytest
from rclpy.time import Time
from std_msgs.msg import String
from test_coordinator import coordinator,feed
from test_local_path_executor import executor,Capture
from test_execution_continuity import obstacle
from morai_merge.executor import MergePathExecutor
from morai_merge.execution_bundle import pack_bundle
from morai_merge.execution_context import mark_scope


def queue_current(n,t):
    old=n.base;feed(n,t)
    state=copy.deepcopy(n.state);objects=copy.deepcopy(n.objects);base=copy.deepcopy(n.base)
    n.base=old
    return state,objects,base


def test_ordinary_forwarding_consumes_new_pose_scan_and_proposal_before_expiry(coordinator):
    n=coordinator;n.retain_ordinary_geometry=True;n.advisor.sections=[]
    feed(n,1000.);old_state=n.state;old_objects=n.objects;old_base=n.base
    state,objects,base=queue_current(n,1001.)
    n.state=old_state;n.objects=old_objects;n.base=old_base
    for key,msg in [('state',state),('objects',objects),('base',base)]:n.merge_inputs.put(key,msg)
    out=n._normal(dict(state='NO_MERGE_AHEAD'),1000.)
    assert out.valid and not out.blocked and out.header.stamp==base.header.stamp
    assert n.state is state and n.objects is objects
    assert n.ordinary_transport_audit['base_age_s']==0.


def test_expired_geometry_uses_new_sensor_batch_without_renewing_generation(coordinator):
    n=coordinator;n.retain_ordinary_geometry=True;n.advisor.sections=[]
    feed(n,1000.);old=n.base;old_state=n.state;old_objects=n.objects
    state,objects,_=queue_current(n,1001.)
    n.state=old_state;n.objects=old_objects;n.base=old
    n.merge_inputs.put('state',state);n.merge_inputs.put('objects',objects)
    out=n._normal(dict(state='NO_MERGE_AHEAD'),1001.)
    assert out.valid and out.header.stamp==old.header.stamp and out.obstacle_stamp==old.obstacle_stamp
    n.objects.header.stamp.sec-=2
    assert n._normal(dict(state='NO_MERGE_AHEAD'),1001.).blocked


def test_proposal_arriving_in_final_occupancy_refresh_replaces_pre_refresh_wait(coordinator,monkeypatch):
    n=coordinator;n.retain_ordinary_geometry=True;n.dynamic_merge=True;n.advisor.sections=[]
    feed(n,1000.);base=copy.deepcopy(n.base);n.base=None
    original=n._refresh_execution_occupancy
    def late(previous):
        n.merge_inputs.put('base',base)
        return original(previous)
    monkeypatch.setattr(n,'_refresh_execution_occupancy',late)
    n.tick()
    assert n.output.msg.valid and not n.output.msg.blocked
    assert n.output.msg.header.stamp==base.header.stamp
    assert json.loads(n.control_status.msg.data)['ordinary_lattice_transport']['late_refresh_retry']


@pytest.fixture
def ordinary_executor(executor):
    base=executor;e=MergePathExecutor();e.output=Capture();e.status_pub=Capture();e.path_pub=Capture()
    e.retain_validated_geometry=True;e.cfg.smooth_global_return_enabled=True
    now=base.get_clock().now();e.test_ns=now.nanoseconds
    e.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=e.test_ns))
    e.on_route(copy.deepcopy(base.route));e.on_state(copy.deepcopy(base.state))
    plan=copy.deepcopy(base.candidate);plan.status='RETURN_GLOBAL_SMOOTH'
    e.queue_execution_bundle(String(data=pack_bundle(plan,base.objects)));e.tick()
    assert e.output.msg.valid,json.loads(e.status_pub.msg.data)
    yield e
    e.destroy_node()


def wait_bundle(e,*,fault=None):
    e.test_ns+=1_100_000_000
    e.state.header.stamp=Time(nanoseconds=e.test_ns).to_msg()
    objects=copy.deepcopy(e.objects);objects.header.stamp=copy.deepcopy(e.state.header.stamp)
    msg=copy.deepcopy(e.candidate);msg.header.stamp=copy.deepcopy(e.state.header.stamp)
    msg.obstacle_stamp=objects.header.stamp;msg.valid=False;msg.blocked=True;msg.status='MERGE: WAIT_LATTICE_CANDIDATE';msg.poses=[];msg.target_speed_mps=0.
    if fault=='state':e.state.header.stamp.sec-=2
    if fault=='objects':objects.header.stamp.sec-=2
    if fault in ('scope','scope_old_route','scope_orphan'):
        key=[e.route.header.stamp.sec,e.route.header.stamp.nanosec]
        if fault=='scope_old_route':key[0]-=1
        mark_scope(objects,key,False,3.)
        if fault=='scope_orphan':objects.status='merge_rear_yield=1'
    if fault=='end':e.state.pose.position.x=34.
    if fault=='obstacle':
        e.on_objects(objects);obstacle(e);objects=e.objects
    e.queue_execution_bundle(String(data=pack_bundle(msg,objects)));e.tick()


def test_transient_mux_wait_revalidates_same_return_instead_of_erasing_it(ordinary_executor):
    e=ordinary_executor;old=e.candidate;stamp=copy.deepcopy(old.header.stamp)
    wait_bundle(e)
    assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
    assert e.candidate is old and old.header.stamp==stamp
    assert e.output.msg.target_speed_mps>0 and e.output.msg.status=='RETURN_GLOBAL_SMOOTH'
    assert json.loads(e.status_pub.msg.data)['ordinary_path_replanning_wait']['reason']=='MERGE: WAIT_LATTICE_CANDIDATE'
    assert e.count_publishers('/vehicle/control_cmd')==0


@pytest.mark.parametrize('fault',['state','objects','scope','scope_old_route','scope_orphan','end','obstacle'])
def test_mux_wait_never_bypasses_freshness_merge_scope_body_or_finite_end(ordinary_executor,fault):
    e=ordinary_executor;wait_bundle(e,fault=fault)
    assert e.output.msg.blocked and not e.output.msg.valid
    if fault.startswith('scope'):assert e.candidate is None


@pytest.mark.parametrize('status',['FINISHED','MERGE: USER_STOP','BLOCKED: FULL_BODY_COLLISION'])
def test_explicit_stop_still_revokes_the_checked_return(ordinary_executor,status):
    e=ordinary_executor;msg=copy.deepcopy(e.candidate);msg.valid=False;msg.blocked=True;msg.status=status
    e.queue_execution_bundle(String(data=pack_bundle(msg,e.objects)));e.tick()
    assert e.output.msg.blocked and e.candidate is None


def test_wait_cannot_switch_a_committed_merge_back_to_the_old_ramp(ordinary_executor):
    e=ordinary_executor;e.merge_candidate_tag='MERGE_LOCAL';e.validator.enabled=True
    wait_bundle(e)
    assert e.output.msg.blocked and e.candidate is None


def test_wait_restores_checked_return_instead_of_admitting_unchecked_replacement(ordinary_executor):
    e=ordinary_executor;old=e.candidate
    proposal=copy.deepcopy(old)
    for p in proposal.poses:p.pose.position.y=.4
    e.on_candidate(proposal);assert e.candidate is proposal and e.validated_candidate is None
    wait_bundle(e)
    assert e.output.msg.valid and e.candidate is old
    assert all(p.pose.position.y==0. for p in e.output.msg.poses)


def test_wait_restoration_preserves_pending_proposal_observation_barrier(ordinary_executor):
    e=ordinary_executor;old=e.candidate;future=e.test_ns+1_300_000_000
    proposal=copy.deepcopy(old);proposal.obstacle_stamp=Time(nanoseconds=future).to_msg()
    e.on_candidate(proposal)
    wait_bundle(e)
    assert e.output.msg.blocked and 'WAIT_REJECTED_SEARCH_OCCUPANCY'in e.output.msg.status
    assert e.candidate is old
    wait_bundle(e)
    assert e.output.msg.valid and e.candidate is old
