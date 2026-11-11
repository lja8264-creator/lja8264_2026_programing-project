"""Geometry, closed-loop tracking and isolated watchdog/output tests."""
import copy
import json
import math
import os
from pathlib import Path
import struct
from types import SimpleNamespace

import numpy as np
import pytest

from core import Settings,Slew,assess,camera_pose,center_path,pursuit


ROOT=Path(__file__).resolve().parents[2]
SENSOR=ROOT/'src/morai_camera/config/camera1_sensor.json'
POSE=camera_pose(SENSOR)


def lane(y=None,*,stamp=1000.,width=640,height=480,far_m=5.):
    rows=np.linspace(0,1,100);forward=far_m-rows*(far_m-.8)
    x=POSE[0]+forward
    lateral=np.zeros_like(x)if y is None else y(x)
    center=(.5-(lateral-POSE[1])/5.6)*(width-1)
    coef=np.polyfit(rows,center,2)
    def fit(offset):
        values=coef.copy();values[-1]+=offset
        return dict(coefficients=values.tolist(),y_min=0,y_max=height-1)
    return dict(status='detected',stamp=dict(sec=int(stamp),nanosec=round((stamp-int(stamp))*1e9)),
        frame_id='Camera-1',coordinate_system='bev_pixels',image_height=height,image_width=width,
        bev=dict(camera_id=1,origin='camera_ground_projection',sensor_file=str(SENSOR),
            ground_reference='saved_sensor_origin_horizontal_plane',near_m=.8,far_m=far_m,width_m=5.6),
        left=fit(-1.75*(width-1)/5.6),right=fit(1.75*(width-1)/5.6),center=fit(0))


def test_metric_direction_and_resolution_scaling():
    cfg=Settings(speed_kmh=20.);baseline=None
    for w,h in ((640,480),(960,540),(1920,1080)):
        path,result=assess(lane(width=w,height=h),POSE,1000.,0.,cfg)
        np.testing.assert_allclose(path['xy'][[0,-1],0],[4.389,8.589])
        np.testing.assert_allclose(path['xy'][:,1],0.,atol=1e-12)
        assert abs(result['angle'])<1e-12
        assert result['target_mps']==pytest.approx(20/3.6)
        if baseline is not None:np.testing.assert_allclose(path['xy'],baseline,atol=1e-10)
        baseline=path['xy']


@pytest.mark.parametrize('offset',[-.5,.5])
def test_turn_sign_and_morai_packet(offset):
    from morai_vehicle_interface.vehicle_command_bridge import control_packet
    path,desired=assess(lane(lambda x:np.full_like(x,offset)),POSE,1000.,2.,Settings())
    assert desired['angle']*offset>0
    packet=control_packet(3.,desired['angle'],False,181)
    payload_offset=len(b'#MoraiCtrlCmd$')+4+12
    assert struct.unpack_from('<BBBfffff',packet,payload_offset)[-1]*offset<0


def test_camera_mount_yaw_is_applied_in_ground_plane():
    cfg=Settings();pose=POSE.copy();pose[2]=math.radians(5.)
    path=center_path(lane(),pose,1000.,cfg)
    raw=np.array([.8,-POSE[1]])
    c,s=math.cos(pose[2]),math.sin(pose[2])
    expected=POSE[:2]+np.array([[c,-s],[s,c]])@raw
    np.testing.assert_allclose(path['xy'][0],expected)


@pytest.mark.parametrize('fault',['stale','future','estimated','held','missing','nan','reversed','frame','camera2','support'])
def test_bad_or_unobserved_center_is_rejected(fault):
    data=lane()
    if fault=='stale':data['stamp']['sec']-=1
    if fault=='future':data['stamp']['sec']+=1
    if fault in ('estimated','held'):data['status']=fault
    if fault=='missing':data['center']=None
    if fault=='nan':data['center']['coefficients'][0]=float('nan')
    if fault=='reversed':data['left'],data['right']=data['right'],data['left']
    if fault=='frame':data['frame_id']='Camera-2'
    if fault=='camera2':data['bev']['camera_id']=2
    if fault=='support':data['center']['y_max']=15
    with pytest.raises((ValueError,TypeError)):
        assess(data,POSE,1000.,2.,Settings())


def test_target_stays_on_visible_center_and_limits_tight_curvature():
    path,desired=assess(lane(lambda x:.006*(x-4.)**2),POSE,1000.,20.,Settings())
    assert path['xy'][0,0]<=desired['target_xy'][0]<=path['xy'][-1,0]
    assert desired['target_xy'][1]==pytest.approx(np.interp(desired['target_xy'][0],path['xy'][:,0],path['xy'][:,1]))
    sharp=dict(path);sharp['xy']=np.column_stack((np.linspace(4.4,8.6,80),.15*np.linspace(0,4.2,80)**2))
    curved=pursuit(sharp,5.,Settings(speed_kmh=40.))
    assert curved['target_mps']<40/3.6


def test_steering_and_acceleration_slew():
    cfg=Settings();slew=Slew();desired=dict(angle=.4,target_mps=5.)
    target,angle=slew.update(desired,.05,cfg)
    assert target==pytest.approx(.125)
    assert angle==pytest.approx(math.radians(45)*.05)
    desired['target_mps']=.01
    assert slew.update(desired,.05,cfg)[0]==.01
    slew.reset();assert slew.angle==slew.target==0.


def acceleration_run(acceleration):
    from morai_vehicle_interface.longitudinal_control import SpeedPID
    cfg=Settings(target_rise_mps2=acceleration)
    slew=Slew();pid=SpeedPID(max_accel=cfg.target_rise_mps2,max_decel=2.,acceleration_feedforward=True)
    speed=0.;peak=0.;dt=.05
    for i in range(600):
        target,_=slew.update(dict(angle=0.,target_mps=60/3.6),dt,cfg,speed)
        command=pid.update(target,speed,1000.+i*dt)
        peak=max(peak,command);speed=max(0.,speed+command*dt)
        if speed*3.6>=59.:return dict(time_to_59_s=(i+1)*dt,peak_acceleration_mps2=peak)
    raise AssertionError('Acceleration model did not reach target')


def test_higher_acceleration_reaches_cruise_sooner_within_the_new_limit():
    old=acceleration_run(1.5);new=acceleration_run(Settings().target_rise_mps2)
    assert new['time_to_59_s']<old['time_to_59_s']*.75
    assert 1.5<new['peak_acceleration_mps2']<=2.5


@pytest.mark.parametrize('radius',[None,60.,-60.])
def test_kinematic_closed_loop_returns_to_center_without_global_route(radius):
    from morai_vehicle_interface.longitudinal_control import SpeedPID
    cfg=Settings(speed_kmh=20.);slew=Slew();pid=SpeedPID(max_accel=cfg.target_rise_mps2,max_decel=2.)
    x,y,yaw,speed=0.,.35,0.,0.;errors=[]
    dt=.05
    for index in range(500):
        now=1000.+index*dt
        def local_road(xx):
            # Solve the world straight line or circle in the ego frame.
            if radius is None:return (-y-xx*math.sin(yaw))/math.cos(yaw)
            cy=radius
            a=(y-cy)*math.cos(yaw)-x*math.sin(yaw)
            b=x*x+(y-cy)**2-radius*radius+xx*xx+2*xx*(x*math.cos(yaw)+(y-cy)*math.sin(yaw))
            roots=np.stack((-a+np.sqrt(np.maximum(0,a*a-b)),-a-np.sqrt(np.maximum(0,a*a-b))))
            return np.take_along_axis(roots,np.argmin(np.abs(roots),axis=0)[None],axis=0)[0]
        data=lane(local_road,stamp=now)
        path,desired=assess(data,POSE,now,speed,cfg)
        target,angle=slew.update(desired,dt,cfg)
        acceleration=pid.update(target,speed,now)
        speed=max(0.,speed+acceleration*dt)
        yaw+=speed/cfg.wheelbase_m*math.tan(angle)*dt
        x+=speed*math.cos(yaw)*dt;y+=speed*math.sin(yaw)*dt
        error=abs(y)if radius is None else abs(math.hypot(x,y-radius)-abs(radius))
        errors.append(error)
    assert max(errors)<.65
    assert max(errors[-100:])<.2
    assert speed*3.6>19.


@pytest.fixture
def isolated_ros():
    import rclpy
    if os.environ.get('ROS_DOMAIN_ID')not in ('188','189'):pytest.fail('Use isolated ROS_DOMAIN_ID=188 or 189')
    rclpy.init()
    yield
    rclpy.shutdown()


def args(tmp_path):
    return SimpleNamespace(speed_kmh=20.,drive=False,no_window=True,duration_s=120.,distance_m=500.,log_dir=str(tmp_path),lease_fd=None)


def test_preview_has_no_command_socket_or_normal_control_publisher(isolated_ros,tmp_path):
    from app import Actuator,Controller
    c=Controller(args(tmp_path));a=Actuator(args(tmp_path))
    try:
        assert a.sock is None
        a.send(5.,.2,False,1.)  # preview cannot transmit even if called directly
        assert not c.start()[0]
        assert c.count_publishers('/vehicle/control_cmd')==0
        assert c.count_publishers('/planning/local_path')==0
    finally:c.destroy_node();a.destroy_node()


def test_raw_drive_invocation_requires_the_exclusive_runner_lease(tmp_path):
    from app import Actuator
    settings=args(tmp_path);settings.drive=True
    with pytest.raises(ValueError,match='DRIVE_REQUIRES_TEST_RUNNER'):Actuator(settings)


def test_actuator_controller_timeout_sends_stop_and_latches(isolated_ros,tmp_path):
    from app import Actuator
    a=Actuator(args(tmp_path));sent=[]
    a.send=lambda *values,**kw:sent.append((values,kw))
    a.assessment=lambda:(dict(stamp=1000.),dict(target_mps=20/3.6))
    a.session=True;a.command=None
    try:
        a.tick()
        assert sent==[((),{})]
        assert a.latched
        assert a.pid.diagnostics['state']=='RESET'
    finally:a.destroy_node()


def test_independent_controller_actuator_start_track_and_lane_loss(isolated_ros,tmp_path):
    import time
    from rclpy.time import Time
    from std_msgs.msg import String
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from app import Actuator,Controller
    class Capture:
        def publish(self,msg):self.msg=msg
    class FakeSocket:
        def __init__(self):self.packets=[]
        def sendto(self,packet,address):self.packets.append(packet)
        def close(self):pass
    ca=args(tmp_path);ca.drive=True
    c=Controller(ca);a=Actuator(args(tmp_path));fake=FakeSocket()
    # Test the drive path with a fake socket; no simulator packet can escape.
    a.sock=fake;a.args.drive=True
    c.command=Capture();a.status=Capture();c.path_pub=Capture()
    c.competing_command_owner=lambda:False
    a.count_publishers=lambda topic:1 if topic=='/camera1_test/control_cmd'else 0
    def step(index,missing=False):
        now=1000.+index*.05
        for node in (c,a):
            node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now))
            state=CmdAndPoseVel();state.status=1;state.status_packet_length=245;state.map_id=1
            state.child_frame_id='base_link';state.header.frame_id='morai_local';state.pose.orientation.w=1.
            state.header.stamp=Time(seconds=now).to_msg()
            node.on_state(state)
            data=lane(stamp=now)
            if missing:data['status']='not found';data['center']=None
            node.on_lane(String(data=json.dumps(data)))
        c.last_tick=time.monotonic()-.05
        c.tick();a.on_command(c.command.msg);a.tick();c.on_actuator(a.status.msg)
    try:
        assert not c.start()[0]
        for i in range(5):step(i)
        assert c.stable==5 and c.start()[0]
        step(5)
        assert c.active and c.slew.target>0 and a.session
        offset=len(b'#MoraiCtrlCmd$')+4+12
        assert struct.unpack_from('<BBB',fake.packets[-1],offset)[2]==3
        step(6,missing=True)
        assert not c.active and c.slew.target==0 and a.latched
        assert not c.path_pub.msg.poses
        assert struct.unpack_from('<BBB',fake.packets[-1],offset)[2]==1
    finally:c.destroy_node();a.destroy_node()


def test_preview_geometry_works_without_vehicle_input_but_drive_requires_it(isolated_ros,tmp_path):
    from rclpy.time import Time
    from std_msgs.msg import String
    from app import Controller
    c=Controller(args(tmp_path))
    try:
        c.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1000.))
        c.on_lane(String(data=json.dumps(lane())))
        path,desired=c.assessment()
        assert len(path['xy'])==80 and desired['target_mps']>0.
        c.args.drive=True
        with pytest.raises(ValueError,match='WAIT_VEHICLE_STATE'):c.assessment()
    finally:c.destroy_node()


def test_navigation_lock_cannot_be_acquired_twice(tmp_path):
    from runner import open_lock,lock_in_use
    path=tmp_path/'navigation.lock'
    handle=open_lock(path)
    try:
        assert lock_in_use(path)
        with pytest.raises(RuntimeError):open_lock(path)
    finally:handle.close()
    assert not lock_in_use(path)


def test_60kmh_cruise_is_available_on_straight_observed_15m_lane():
    cfg=Settings();cfg.validate()
    path,result=assess(lane(far_m=15.),POSE,1000.,60/3.6,cfg)
    assert result['target_mps']==pytest.approx(60/3.6)
    assert 8.<result['target_xy'][0]<=path['xy'][-1,0]
    assert result['target_xy'][0]==pytest.approx(5.+(60/3.6)*.5)
    assert abs(result['angle'])<1e-12


def test_short_observation_does_not_get_extended_to_enable_60():
    cfg=Settings();path,result=assess(lane(far_m=5.),POSE,1000.,60/3.6,cfg)
    assert result['target_mps']<60/3.6
    assert result['target_xy'][0]<=path['xy'][-1,0]


def test_speed_above_simulator_test_ceiling_is_rejected():
    with pytest.raises(ValueError):Settings(speed_kmh=60.1).validate()


def test_60kmh_straight_kinematic_tracking_converges_with_long_observation():
    from morai_vehicle_interface.longitudinal_control import SpeedPID
    cfg=Settings();slew=Slew();pid=SpeedPID(max_accel=cfg.target_rise_mps2,max_decel=2.)
    y,yaw,speed=.35,0.,0.;errors=[];dt=.05
    for index in range(600):
        now=1000.+index*dt
        data=lane(lambda xx:(-y-xx*math.sin(yaw))/math.cos(yaw),stamp=now,
                  width=1920,height=1080,far_m=15.)
        path,desired=assess(data,POSE,now,speed,cfg)
        target,angle=slew.update(desired,dt,cfg)
        speed=max(0.,speed+pid.update(target,speed,now)*dt)
        yaw+=speed/cfg.wheelbase_m*math.tan(angle)*dt
        y+=speed*math.sin(yaw)*dt;errors.append(abs(y))
    assert speed*3.6>59.
    assert max(errors)<.6 and max(errors[-100:])<.2


def test_stop_keeps_last_steering_instead_of_recentering_during_braking(isolated_ros,tmp_path):
    from app import Actuator
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    class FakeSocket:
        def __init__(self):self.packets=[]
        def sendto(self,packet,address):self.packets.append(packet)
        def close(self):pass
    a=Actuator(args(tmp_path));a.sock=FakeSocket();a.state=CmdAndPoseVel();a.state.status_packet_length=245
    a.last_sent_angle=.04
    try:
        a.send()
        offset=len(b'#MoraiCtrlCmd$')+4+12
        packet=struct.unpack_from('<BBBfffff',a.sock.packets[-1],offset)
        assert packet[2]==1 and packet[-1]!=0.
        assert packet[-1]==pytest.approx(-.04/math.radians(36.25))
    finally:a.destroy_node()


@pytest.mark.parametrize('scalar',[float,np.float64])
def test_actuator_new_lower_speed_cap_clamps_command_without_latching(isolated_ros,tmp_path,scalar):
    import time
    from app import Actuator
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from rclpy.time import Time
    a=Actuator(args(tmp_path));sent=[]
    a.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1000.))
    a.state=CmdAndPoseVel();a.state.map_id=1;a.state.header.stamp=Time(seconds=1000.).to_msg()
    a.command=dict(stamp_s=1000.,lane_stamp_s=1000.,map_id=1,active=True,stop=False,target_mps=5.,angle_rad=0.)
    a.command_rx=time.monotonic();a.send=lambda *values,**kw:sent.append(values)
    a.count_publishers=lambda topic:1
    a.assessment=lambda:(dict(stamp=1000.),dict(target_mps=scalar(2.)))
    try:
        a.tick()
        assert a.session and not a.latched
        assert sent[-1][0]==2.
        assert a.pid.diagnostics['target_mps']==2.
        assert type(a.pid.diagnostics['saturated'])is bool
        json.dumps(a.pid.diagnostics)
    finally:a.destroy_node()


def test_delayed_hd_lane_requires_motion_coverage_and_preserves_source_expiry(isolated_ros,tmp_path):
    from app import Inputs
    from rclpy.time import Time
    from std_msgs.msg import String
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    settings=args(tmp_path);settings.drive=True;settings.speed_kmh=60.
    n=Inputs('motion_coverage_test',settings)
    try:
        now=[1000.4];n.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now[0]))
        for i in range(9):
            t=1000.+i*.05;state=CmdAndPoseVel();state.status=1;state.map_id=1;state.status_packet_length=245
            state.header.frame_id='local';state.child_frame_id='base_link';state.header.stamp=Time(seconds=t).to_msg()
            state.pose.position.x=i*.5;state.pose.orientation.w=1.;state.twist.linear.x=10.;n.on_state(state)
        n.on_lane(String(data=json.dumps(lane(stamp=1000.,far_m=15.))))
        p,desired=n.assessment()
        assert p['stamp']==1000.
        assert p['xy'][-1,0]==pytest.approx(18.589-4.)
        assert n.motion_audit['compensated_translation_m']==pytest.approx(4.)
        partial=lane(stamp=1000.3,far_m=15.);partial['status']='estimated';partial['left']=None
        n.on_lane(String(data=json.dumps(partial)))
        retained,_=n.assessment()
        assert retained['stamp']==1000. and n.motion_audit['previous_pair_used']
        assert retained['xy'][-1,0]==pytest.approx(p['xy'][-1,0])
        partial['bev']['far_m']=5.
        n.on_lane(String(data=json.dumps(partial)))
        with pytest.raises(ValueError,match='LANE_PAIR_NOT_DETECTED'):n.assessment()
        n.on_lane(String(data=json.dumps(lane(stamp=1000.,far_m=15.))))
        n.motion.clear()
        with pytest.raises(ValueError,match='MOTION_HISTORY'):n.assessment()
        now[0]=1000.51
        with pytest.raises(ValueError,match='CAMERA_STALE'):n.assessment()
    finally:n.destroy_node()
