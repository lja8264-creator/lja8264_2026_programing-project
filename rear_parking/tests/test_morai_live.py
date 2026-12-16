import json
import math
from pathlib import Path
import socket
import struct
import time
import os
import signal
import numpy as np
import pytest
from parking_rl.trial_core import TrialController,GearGuard,braking_clear
from parking_rl.geometry import rotation
from parking_rl.udp_watchdog import WatchdogSender,HEARTBEAT_S
from parking_rl.env import ParkingEnv

ROOT=Path(__file__).resolve().parents[1]
REPORT=ROOT/'reports/morai_commissioning_v1/current_start_feedback_001/report.json'
TRACE=REPORT.with_name('trajectory.json')


@pytest.fixture
def controller():
    c=TrialController(REPORT,TRACE)
    try:yield c
    finally:c.close()


def inputs(c,gear=1):
    s=c.initial;p=np.array([s['x'],s['y']])@rotation(c.world_yaw).T+c.origin;yaw=s['yaw']+c.world_yaw
    state=dict(header=dict(stamp=dict(sec=100,nanosec=0),frame_id='mgeo_local'),status=1,map_id=1,status_packet_length=245,
        pose=dict(position=dict(x=p[0],y=p[1]),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))),twist=dict(linear=dict(x=0.)))
    tel=dict(stamp_sec=100.,map_id=1,frame_id='mgeo_local',packet_length=245,gear=gear,front_steer_angle_deg_raw=0.,length_m=4.47,width_m=1.82,wheelbase_m=2.7)
    return state,tel


def test_measured_p_gear_does_not_invoke_rear_policy_or_fabricate_drive(controller,monkeypatch):
    s,t=inputs(controller);info=controller.observe(s,t,[],100.02,[.02,.02]);controller.check_start()
    def fail(_):raise AssertionError('P gear must not invoke a neural controller')
    monkeypatch.setattr(controller.rear,'predict',fail)
    assert controller.env.state.gear==0 and info['wire_gear']==1
    assert controller.decision(1.)['speed']==0


def test_stale_state_and_changed_start_are_rejected(controller):
    s,t=inputs(controller)
    with pytest.raises(ValueError,match='STALE'):controller.observe(s,t,[],101.,[.01,.01])
    s['pose']['position']['x']+=.05
    controller.observe(s,t,[],100.02,[.01,.01])
    with pytest.raises(ValueError,match='START_CHANGED'):controller.check_start()


def test_near_goal_search_result_is_not_an_accepted_physical_parking_trial(tmp_path):
    report=json.loads(REPORT.read_text());report['clean_connected_success']=False
    report['search_budget_candidate']=True
    p=tmp_path/'unverified_report.json';p.write_text(json.dumps(report))
    with pytest.raises(ValueError,match='physical validation'):TrialController(p,TRACE)


def test_gear_change_brakes_until_continuously_stopped_and_acknowledged():
    g=GearGuard()
    assert g.apply(.2,4,-.15,0.,0.)['reason']=='BRAKE_BEFORE_SHIFT'
    assert g.apply(0.,4,-.15,0.,1.)['gear']==4
    request=g.apply(0.,4,-.15,0.,1.6);assert request['gear']==2 and request['stop']
    assert g.apply(0.,4,-.15,0.,1.7)['reason']=='WAIT_GEAR_ACK'
    assert g.apply(0.,2,-.15,0.,1.8)['reason']=='READY'


def test_missing_gear_ack_is_latched():
    g=GearGuard();g.apply(0.,4,-.15,0.,0.);g.apply(0.,4,-.15,0.,.6)
    with pytest.raises(ValueError,match='TIMEOUT'):g.apply(0.,4,-.15,0.,2.2)
    with pytest.raises(ValueError,match='TIMEOUT'):g.apply(0.,2,-.15,0.,2.3)


def obstacle(x,y,w=.1,h=.1):
    poly=np.array([[x-w/2,y-h/2],[x+w/2,y-h/2],[x+w/2,y+h/2],[x-w/2,y+h/2]])
    return dict(center=np.array([x,y,0.]),size=np.array([w,h,1.]),yaw=0.,polygon=poly,velocity=np.zeros(2))


def test_reverse_braking_checks_rear_body_and_ignores_far_objects(controller):
    v=controller.c
    with pytest.raises(ValueError,match='OBSTACLE'):braking_clear([0.,0.,0.],-.3,-.3,0.,0.,[obstacle(-1.2,0.)],v,.1)
    assert braking_clear([0.,0.,0.],-.3,-.3,0.,0.,[obstacle(10.,10.)],v,.1)['clear']
    with pytest.raises(ValueError,match='OBSTACLE'):braking_clear([0.,0.,0.],.2,.2,0.,0.,[obstacle(3.6,.9)],v,.1)


def test_independent_udp_watchdog_brakes_after_parent_heartbeat_stops(tmp_path):
    sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(1.)
    sender=WatchdogSender(sink.getsockname(),tmp_path/'sender.jsonl')
    try:
        sender.send(.2,0.,4,False);first=sink.recv(4096);payload=struct.unpack_from('<BBBfffff',first,30)
        assert payload[2]==2 and payload[3]==pytest.approx(.72)
        deadline=time.monotonic()+1.;braked=False
        while time.monotonic()<deadline:
            fields=struct.unpack_from('<BBBfffff',sink.recv(4096),30)
            if fields[2]==1:
                assert fields[3]==0. and fields[6]==1.;braked=True;break
        assert braked
        with pytest.raises(RuntimeError):sender.send(.2,0.,4,False)
        # A latched fault permits only braking/standstill gear handling.
        sender.send(0.,0.,1,True)
        deadline=time.monotonic()+1.;park_braked=False
        while time.monotonic()<deadline:
            fields=struct.unpack_from('<BBBfffff',sink.recv(4096),30)
            if fields[1]==1:
                assert fields[2]==1 and fields[3]==0.;park_braked=True;break
        assert park_braked
        with pytest.raises(RuntimeError,match='Latched'):sender.send(.2,0.,4,False)
    finally:sender.close();sink.close()


def test_unarmed_watchdog_sends_no_vehicle_packets(tmp_path):
    sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(.1)
    sender=WatchdogSender(sink.getsockname(),tmp_path/'unarmed.jsonl');sender.close()
    try:
        with pytest.raises(socket.timeout):sink.recv(4096)
        assert (tmp_path/'unarmed.jsonl').read_text()==''
    finally:sink.close()


def test_sender_brakes_and_exits_if_parent_pipe_disappears(tmp_path):
    sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(1.)
    sender=WatchdogSender(sink.getsockname(),tmp_path/'parent_loss.jsonl')
    try:
        sender.send(.2,0.,4,False);sink.recv(4096)
        sender.connection.close();sender.process.join(3.)
        assert not sender.process.is_alive()
        rows=[json.loads(x) for x in (tmp_path/'parent_loss.jsonl').read_text().splitlines()]
        assert rows[-1]['brake'] and rows[-1]['speed_mps']==0.
    finally:
        if sender.process.is_alive():sender.process.terminate();sender.process.join()
        sink.close()


def test_parent_can_send_brake_if_udp_child_exits(tmp_path):
    sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(.5)
    sender=WatchdogSender(sink.getsockname(),tmp_path/'sender_death.jsonl')
    try:
        sender.send(.2,0.,4,False);sink.recv(4096);sender.process.terminate();sender.process.join()
        with pytest.raises(RuntimeError,match='exited'):sender.send(.2,0.,4,False)
        assert sender.fallback_packets==3
        while True:
            fields=struct.unpack_from('<BBBfffff',sink.recv(4096),30)
            if fields[2]==1:
                assert fields[3]==0;break
    finally:sender.close();sink.close()


def test_sender_stall_triggers_parent_braking_from_missing_ack(tmp_path):
    sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(.5)
    sender=WatchdogSender(sink.getsockname(),tmp_path/'sender_stall.jsonl')
    try:
        sender.send(.2,0.,4,False);sink.recv(4096);os.kill(sender.process.pid,signal.SIGSTOP)
        time.sleep(HEARTBEAT_S+.15)
        with pytest.raises(RuntimeError,match='acknowledgement'):sender.send(.2,0.,4,False)
        assert sender.fallback_packets==3
    finally:
        if sender.process.is_alive():os.kill(sender.process.pid,signal.SIGCONT)
        sender.close();sink.close()


def test_full_observed_state_controller_with_speed_cap_and_gear_ack_finishes(controller):
    data=json.loads(TRACE.read_text());sim=ParkingEnv(data['config']);sim.reset(seed=data['seed'],options=data['options'])
    guard=GearGuard();count=controller.rear.norm.obs_rms.count;now=100.;pilot_paused=False
    try:
        for index in range(400):
            s=sim.state;p=s.pose()[:2]@rotation(controller.world_yaw).T+controller.origin;yaw=s.yaw+controller.world_yaw
            state,tel=inputs(controller,gear=4 if s.gear==1 else 2)
            sec=int(now);state['header']['stamp']=dict(sec=sec,nanosec=round((now-sec)*1e9));tel['stamp_sec']=now
            state['pose']['position'].update(x=p[0],y=p[1]);state['pose']['orientation'].update(z=math.sin(yaw/2),w=math.cos(yaw/2))
            state['twist']['linear']['x']=s.speed;tel['front_steer_angle_deg_raw']=math.degrees(s.steer)
            controller.observe(state,tel,[],now,[0.,0.])
            if index==16:
                # Verify that an intentional stopped pilot checkpoint does not
                # reset or teleport the vehicle or restart the approach.
                command=dict(speed=0.,steer=s.steer)
            elif index in (17,18):command=dict(speed=0.,steer=s.steer)
            else:
                if index==19:controller.last_decision=None;pilot_paused=True
                command=controller.decision(now)
            output=guard.apply(s.speed,tel['gear'],command['speed'],command['steer'],now)
            if output['gear']!=tel['gear']:
                assert abs(s.speed)<=.025
                # Explicit mock hardware gear acknowledgement while stopped.
                s.gear=1 if output['gear']==4 else -1
            action=[output['steer']/sim.c['max_steer'],0. if output['stop'] else output['speed']/sim.c['max_speed']]
            _,_,t,u,info=sim.step(action);now+=.5
            if t or u:break
        assert pilot_paused and controller.switched and info['reason']=='success' and info['line_crossings']==0
        assert controller.rear.norm.obs_rms.count==count
    finally:sim.close()


def test_crossing_path_compares_position_and_heading_on_the_same_branch(controller):
    s,t=inputs(controller,gear=4);a=controller.initial;x,y,yaw=a['x'],a['y'],a['yaw']
    controller.path=np.array([[x-.1,y,yaw+.4],[x+.1,y,yaw+.4],
                              [x+.1,y+.04,yaw],[x-.1,y+.04,yaw]])
    info=controller.observe(s,t,[],100.02,[.01,.01])
    assert info['path_error_m']<=.04+1e-6 and info['path_yaw_error_rad']<.16
    # A correct heading on a remote branch cannot justify a near wrong heading.
    controller.path[2:,1]=y+.25
    controller.path[1,0]=x+1.
    controller.path[2,0]=x+1.
    with pytest.raises(ValueError,match='TRACKING_DEVIATION'):
        controller.observe(s,t,[],100.02,[.01,.01])


def test_paint_penalty_acceptance_requires_actual_full_physical_success(tmp_path):
    report_path=ROOT/'reports/morai_target_fix_v1/penalized_selection/angled_03/route_00/replay/report.json'
    trace_path=report_path.with_name('trajectory.json')
    report=json.loads(report_path.read_text())
    assert report['result']['line_crossings']>0 and not report['clean_connected_success']
    assert report['paint_reward_total']<0 and report['deployment_accepted']
    c=TrialController(report_path,trace_path)
    try:assert c.spec['require_zero_paint'] is False
    finally:c.close()
    # Merely adding the acceptance flag cannot authorize an unsuccessful replay.
    report['result']['reason']='timeout';p=tmp_path/'timeout_report.json';p.write_text(json.dumps(report))
    with pytest.raises(ValueError,match='physical validation'):TrialController(p,trace_path)


def test_ownership_counts_verified_ros2_launcher_child_once(monkeypatch):
    import psutil
    from types import SimpleNamespace
    from parking_rl.morai_live import command_processes
    tail=['--ros-args','-p','drive_enabled:=false']
    wrapper=SimpleNamespace(pid=900001,info=dict(pid=900001,cmdline=['python3','/opt/ros/jazzy/bin/ros2','run','morai_vehicle_interface','vehicle_command_bridge',*tail],create_time=1.))
    child=SimpleNamespace(pid=900002,info=dict(pid=900002,cmdline=['python3','/install/lib/morai_vehicle_interface/vehicle_command_bridge',*tail],create_time=2.))
    monkeypatch.setattr(psutil,'process_iter',lambda fields:[wrapper,child])
    monkeypatch.setattr(psutil,'Process',lambda pid:SimpleNamespace(children=lambda recursive=False:[child]))
    assert set(command_processes())=={child.pid}
    # An unrelated sender or changed invocation remains a conflict.
    child.info['cmdline'][-1]='drive_enabled:=true'
    assert set(command_processes())=={wrapper.pid,child.pid}
    child.info['cmdline'][-1]='drive_enabled:=false'
    extra=SimpleNamespace(pid=900003,info=dict(pid=900003,cmdline=child.info['cmdline'].copy(),create_time=3.))
    monkeypatch.setattr(psutil,'process_iter',lambda fields:[wrapper,child,extra])
    assert set(command_processes())=={child.pid,extra.pid}


def test_stop_acknowledgement_waits_for_kernel_state(monkeypatch):
    import psutil
    from types import SimpleNamespace
    from parking_rl.morai_live import wait_stopped_owner
    statuses=iter(['running','stopped'])
    monkeypatch.setattr(psutil,'Process',lambda pid:SimpleNamespace(create_time=lambda:12.,status=lambda:next(statuses)))
    wait_stopped_owner(7,12.)
    monkeypatch.setattr(psutil,'Process',lambda pid:SimpleNamespace(create_time=lambda:13.,status=lambda:'stopped'))
    with pytest.raises(ValueError,match='PID_CHANGED'):wait_stopped_owner(7,12.)
    monkeypatch.setattr(psutil,'Process',lambda pid:SimpleNamespace(create_time=lambda:12.,status=lambda:'running'))
    with pytest.raises(ValueError,match='STOP_TIMEOUT'):wait_stopped_owner(7,12.,timeout=0.)


@pytest.mark.parametrize('message',[
    'Canonical obstacle input invalid: Tracked obstacle input missing/stale',
    'Canonical obstacle input invalid: Raw obstacle input invalid: STALE_LIDAR',
    'Canonical obstacle input invalid: Raw obstacle input stale',
    'WAIT_SYNCHRONIZED_STATE_AND_STEERING',
])
def test_known_wrapped_input_gaps_enter_braked_recovery(message):
    from parking_rl.morai_live import recoverable_observation_error
    assert recoverable_observation_error(ValueError(message))


@pytest.mark.parametrize('message',[
    'Canonical obstacle frame/map mismatch',
    'Invalid canonical obstacle geometry',
    'Canonical obstacle input invalid: Raw obstacle input invalid: GROUND_UNCERTAIN',
    'Canonical obstacle input invalid: Raw obstacle frame mismatch',
    'Canonical obstacle input invalid: Tracked obstacle input missing/stale corrupted',
    'COMMAND_OWNERSHIP_LOST',
])
def test_unknown_and_geometry_faults_remain_fatal(message):
    from parking_rl.morai_live import recoverable_observation_error
    assert not recoverable_observation_error(ValueError(message))


@pytest.mark.parametrize('leaf',['LIDAR STALE','Canonical obstacle input stale','Tracked obstacle input missing/stale','STALE_LIDAR'])
@pytest.mark.parametrize('depth',[0,1,2,4])
def test_nested_stale_wrappers_recover_without_broadening_causes(leaf,depth):
    from parking_rl.morai_live import recoverable_observation_error
    prefix='Canonical obstacle input invalid: '*depth
    assert recoverable_observation_error(ValueError(prefix+leaf))
    assert not recoverable_observation_error(ValueError(prefix+'Invalid canonical obstacle geometry'))
    assert not recoverable_observation_error(ValueError(prefix+'Raw obstacle frame mismatch'))
    assert not recoverable_observation_error(ValueError(prefix+'LIDAR STALE corrupted'))
