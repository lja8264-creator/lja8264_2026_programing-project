"""Fresh execution permission resumes without a timer or extra obstacle hold."""
from copy import deepcopy
import time
import pytest
import rclpy
from std_srvs.srv import Trigger
from test_lattice_controller import setup_node,local


def blocked_mission():
    n,route=setup_node()
    n.on_local(local(n,route));n.tick();assert n.active
    m=local(n,route);m.blocked=True;m.status='BLOCKED: collision'
    n.on_local(m);n.tick()
    assert n.started and not n.active and n.obstacle_hold.deadline
    n.immediate_validated_resume=True
    return n,route


def test_fresh_validated_plan_resumes_inside_receive_callback():
    n,route=blocked_mission()
    try:
        n.on_local(local(n,route))
        assert n.active and not n.obstacle_hold.deadline
        assert n.obstacle_hold.since is None
    finally:n.destroy_node();rclpy.shutdown()


def test_manual_stop_is_not_rearmed_by_immediate_valid_plan():
    n,route=blocked_mission()
    try:
        n.stop(Trigger.Request(),Trigger.Response())
        n.on_local(local(n,route))
        assert not n.active and not n.started
    finally:n.destroy_node();rclpy.shutdown()


@pytest.mark.parametrize('fault',['stale_obstacle','wrong_map','blocked','safety_latch'])
def test_immediate_callback_keeps_mandatory_stop_checks(fault):
    n,route=blocked_mission()
    try:
        m=local(n,route)
        if fault=='stale_obstacle':m.obstacle_stamp.sec-=2
        if fault=='wrong_map':m.map_id+=1
        if fault=='blocked':m.blocked=True
        if fault=='safety_latch':
            n.safety_enabled=True;n.safety_status={'emergency_latched':True};n.safety_rx=time.monotonic()
        n.on_local(m)
        assert not n.active
    finally:n.destroy_node();rclpy.shutdown()


def test_sensor_stale_recovery_retains_its_observation_hold():
    n,route=setup_node()
    try:
        n.on_local(local(n,route));n.tick();assert n.active
        m=local(n,route);m.obstacle_stamp=deepcopy(m.obstacle_stamp);m.obstacle_stamp.sec-=2
        n.on_local(m);n.tick();assert n.data_hold.deadline
        n.immediate_validated_resume=True
        n.on_local(local(n,route))
        assert not n.active and n.data_hold.deadline
        n.data_hold.since-=.31
        n.on_local(local(n,route));assert n.active
    finally:n.destroy_node();rclpy.shutdown()


def test_alignment_request_remains_pending_while_guard_plan_is_blocked():
    from concurrent.futures import Future
    from types import SimpleNamespace
    n,route=blocked_mission()
    calls=[]
    try:
        n.alignment_client=SimpleNamespace(service_is_ready=lambda:True,
            call_async=lambda request:(calls.append(request) or Future()))
        m=local(n,route);m.blocked=True;m.status='BLOCKED: GUARD_PREVIEW_NO_BRAKING_SPACE'
        n.on_local(m);n.tick()
        deadline=n.auto_pending_until
        assert n.alignment_pending and deadline>time.monotonic()
        n.tick()
        assert n.alignment_pending and n.auto_pending_until==deadline and len(calls)==1
    finally:n.destroy_node();rclpy.shutdown()
