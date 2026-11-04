"""Geofence, observed free space, reverse planning, control and preview IO."""
import copy
import json
import math
from pathlib import Path
import socket
import struct
import time

import cv2
import numpy as np
import pytest

from morai_camera.parking_grid import ParkingVehicle,ParkingGrid,observed_grid,fit_ground,rotation
from morai_camera.parking_planner import hybrid_parking,ParkingFollower,ParkingPath,integrate,slot_goals,wrap
from morai_camera.parking_mission_core import ParkingMission,CameraParkingCalibration,SensorPresetCalibration,fit_camera_calibration,calibrated_free_slots
from morai_camera.parking_transport import parking_packet,valid_road_packet


def free_grid(stamp=1.):
    return ParkingGrid(np.zeros((250,250),np.int8),[-25.,-25.],.2,stamp,1)


def test_observation_grid_preserves_occlusion_and_unknown_regions():
    vehicle=ParkingVehicle();a=np.linspace(-np.pi,np.pi,1440,endpoint=False)
    ground=np.column_stack((12*np.cos(a),12*np.sin(a),np.full_like(a,-.5)))
    obstacles=np.column_stack((np.full(100,6.),np.linspace(-2,2,100),np.full(100,.5)))
    grid=observed_grid(ground,obstacles,np.zeros(3),[1.066,0],vehicle,1.,1)
    assert grid.classify([[8,-.3],[8,.3],[9,.3],[9,-.3]])=='UNKNOWN'
    assert grid.classify([[5.8,-.3],[5.8,.3],[6.2,.3],[6.2,-.3]])=='OCCUPIED'
    assert grid.classify([[18,-1],[18,1],[19,1],[19,-1]])=='UNKNOWN'
    with pytest.raises(ValueError):observed_grid([],[],np.zeros(3),[1.,0.],vehicle,1.,1)


def test_ground_plane_estimation_ignores_elevated_clutter():
    rng=np.random.default_rng(12);xy=rng.uniform([-10,-6],[12,6],(900,2))
    z=.01*xy[:,0]-.005*xy[:,1]-.4+rng.normal(0,.005,len(xy))
    points=np.column_stack((xy,z));clutter=np.column_stack((rng.uniform([-10,-6],[12,6],(100,2)),rng.uniform(-.1,.15,100)))
    plane=fit_ground(np.vstack((points,clutter)),ParkingVehicle())
    assert plane==pytest.approx([.01,-.005,-.4],abs=.005)


@pytest.mark.parametrize('direction',[1,-1])
def test_bicycle_integration_respects_signed_direction_and_curvature(direction):
    vehicle=ParkingVehicle();angle=.3
    poses=integrate([0,0,0],angle,direction*2.,vehicle.wheelbase)
    assert poses[-1,2]==pytest.approx(direction*2*math.tan(angle)/vehicle.wheelbase)
    assert np.sign(poses[-1,0])==direction


@pytest.mark.parametrize('goal',[[-5,0,0],[-4,5,-math.pi/2]])
def test_reverse_planner_and_closed_loop_follower_reach_goal(goal):
    vehicle=ParkingVehicle();grid=free_grid();path=hybrid_parking([0,0,0],goal,grid,vehicle)
    assert path is not None and np.linalg.norm(path.poses[-1,:2]-goal[:2])<.03
    assert path.directions[-1]==-1 and grid.sweep_clear(path.poses,vehicle)
    ds=np.linalg.norm(np.diff(path.poses[:,:2],axis=0),axis=1)
    dy=np.abs([wrap(a) for a in np.diff(path.poses[:,2])])
    assert np.max(dy/np.maximum(ds,1e-6))<=math.tan(vehicle.max_steer)/vehicle.wheelbase+.005
    follower=ParkingFollower(path,vehicle);pose=np.zeros(3);speed=0.;gear=1
    for i in range(1500):
        command=follower.command(pose,speed,gear,1+i*.05)
        gear=command['gear'];speed=0. if command['stop'] else command['speed_mps']*(1 if gear==4 else -1)
        if command['done']:break
        pose=integrate(pose,command['steering_rad'],speed*.05,vehicle.wheelbase)[-1]
    assert command['done'] and gear==1
    assert np.linalg.norm(pose[:2]-goal[:2])<.06
    assert abs(wrap(pose[2]-goal[2]))<math.radians(4)
    center=np.array(goal[:2])+(vehicle.front-vehicle.rear)/2*np.array([math.cos(goal[2]),math.sin(goal[2])])
    standard_bay=np.array([[2.5,1.25],[2.5,-1.25],[-2.5,-1.25],[-2.5,1.25]])@rotation(goal[2]).T+center
    assert all(cv2.pointPolygonTest(standard_bay.astype(np.float32),tuple(p),False)>=0 for p in vehicle.footprint(pose))


def test_unknown_space_or_occupied_goal_does_not_produce_a_path():
    vehicle=ParkingVehicle();grid=free_grid()
    grid.data[:]=-1
    assert hybrid_parking([0,0,0],[-5,0,0],grid,vehicle) is None


@pytest.mark.parametrize('problem',['stale','obstacle_behind'])
def test_active_reverse_parking_brakes_on_missing_or_blocked_space(problem):
    vehicle=ParkingVehicle();grid=free_grid();mission=ParkingMission(vehicle)
    mission.phase='SEARCH';candidate=dict(id='a',corners=np.array([[-7,-2],[-1,-2],[-1,2],[-7,2]]),goal=np.array([-5,0,0]))
    epoch=mission.begin_plan(candidate);path=hybrid_parking([0,0,0],[-5,0,0],grid,vehicle)
    assert mission.accept_plan(path,epoch,np.zeros(3),grid)
    if problem=='obstacle_behind':
        cell=grid.pixels([[-1.6,0]])[0];grid.data[cell[1],cell[0]]=100;grid.stamp=2.
    command=mission.command(np.zeros(3),-.2,2,grid,2.,1,'mgeo_local')
    assert command['stop'] and command['speed_mps']==0.
    grid=free_grid();cv2.fillConvexPoly(grid.data,grid.pixels(vehicle.footprint([-5,0,0])),100)
    assert hybrid_parking([0,0,0],[-5,0,0],grid,vehicle) is None


def test_entry_trigger_requires_distinct_fresh_samples_in_correct_map():
    mission=ParkingMission(ParkingVehicle());mission.set_entrance([0,0],1,'mgeo_local')
    mission.observe([0,0,0],0,1.,1,'mgeo_local',1.)
    mission.observe([0,0,0],0,1.,1,'mgeo_local',1.1)
    assert mission.phase=='NORMAL'
    mission.observe([0,0,0],0,1.1,1,'mgeo_local',1.1)
    assert mission.phase=='ENTRY_BRAKE'
    mission.observe([0,0,0],0,1.6,1,'mgeo_local',1.6)
    assert mission.phase=='SEARCH'
    mission.observe([0,0,0],0,1.7,2,'mgeo_local',1.7)
    assert mission.phase=='CANCELLED'


def test_reposition_cancels_parking_and_reset_does_not_retrigger_inside():
    mission=ParkingMission(ParkingVehicle());mission.set_entrance([0,0],1,'mgeo_local')
    mission.observe([0,0,0],0,1.,1,'mgeo_local',1.)
    mission.observe([.1,0,0],0,1.1,1,'mgeo_local',1.1)
    mission.observe([20,0,0],0,1.2,1,'mgeo_local',1.2)
    assert mission.phase=='CANCELLED'
    with pytest.raises(ValueError):mission.reset(1.)
    mission.reset(0.)
    mission.observe([.1,0,0],0,2.,1,'mgeo_local',2.)
    assert mission.phase!='ENTRY_BRAKE'


def test_complete_synthetic_entry_selection_reverse_parking_state_machine():
    vehicle=ParkingVehicle();grid=free_grid();mission=ParkingMission(vehicle)
    mission.set_entrance([0,0],1,'mgeo_local')
    for stamp in [1.,1.1,1.6]:mission.observe([0,0,0],0,stamp,1,'mgeo_local',stamp)
    assert mission.phase=='SEARCH'
    corners=np.array([[-6.2,-1.4],[-1.,-1.4],[-1.,1.4],[-6.2,1.4]])
    goals=slot_goals(corners,[True]*4,vehicle,np.zeros(3));assert goals
    goal,entrance=goals[0];candidate=dict(id='synthetic',corners=corners,goal=goal,entrance=entrance)
    epoch=mission.begin_plan(candidate);path=hybrid_parking([0,0,0],goal,grid,vehicle)
    assert mission.accept_plan(path,epoch,np.zeros(3),grid)
    pose=np.zeros(3);speed=0.;gear=1
    for i in range(1500):
        now=2+i*.05;grid.stamp=now  # Fresh observations of the known synthetic world.
        command=mission.command(pose,speed,gear,grid,now,1,'mgeo_local')
        gear=command['gear'];speed=0. if command['stop'] else command['speed_mps']*(1 if gear==4 else -1)
        if mission.phase=='PARKED':break
        pose=integrate(pose,command['steering_rad'],speed*.05,vehicle.wheelbase)[-1]
    assert mission.phase=='PARKED' and command['stop'] and gear==1
    assert all(cv2.pointPolygonTest(corners.astype(np.float32),tuple(p),False)>=0 for p in vehicle.footprint(pose))


def test_follower_stops_at_gear_cusp_and_waits_for_real_ack():
    poses=np.array([[0,0,0],[.6,0,0],[1.2,0,0],[.6,0,0],[0,0,0]],float)
    follower=ParkingFollower(ParkingPath(poses,np.array([1,1,1,-1,-1]),2.4),ParkingVehicle())
    first=follower.command([1.2,0,0],.3,4,1.)
    assert first['stop'] and first['gear']==4
    follower.command([1.2,0,0],0.,4,1.1)
    change=follower.command([1.2,0,0],0.,4,1.5)
    assert change['stop'] and change['gear']==2
    assert follower.command([1.2,0,0],0.,4,1.6)['stop']
    assert not follower.command([1.2,0,0],0.,2,1.7)['stop']


def test_plan_endpoint_must_fit_inside_the_selected_bay():
    vehicle=ParkingVehicle();grid=free_grid();mission=ParkingMission(vehicle);mission.phase='SEARCH'
    candidate=dict(id='a',corners=np.array([[-6.04,-1.1],[-1.27,-1.1],[-1.27,1.1],[-6.04,1.1]]),goal=np.array([-5.,0.,0.]))
    epoch=mission.begin_plan(candidate)
    # A near-goal lattice endpoint is still outside this tightly fitting bay.
    path=ParkingPath(np.array([[0.,0.,0.],[-4.8,0.,0.]]),np.array([-1,-1]),4.8)
    assert not mission.accept_plan(path,epoch,np.zeros(3),grid)
    assert mission.phase=='SEARCH' and mission.reason=='PARKING_PLAN_RECHECK_FAILED'


def test_completion_waits_for_measured_parking_gear():
    mission=ParkingMission(ParkingVehicle());mission.phase='FINALIZE'
    c=mission.command(np.zeros(3),0.,2,None,1.,1,'mgeo_local')
    assert mission.phase=='FINALIZE' and c['stop'] and c['gear']==1
    mission.command(np.zeros(3),0.,1,None,1.1,1,'mgeo_local')
    assert mission.phase=='PARKED'


@pytest.mark.parametrize('gear',[1,2,3,4])
@pytest.mark.parametrize('layout',[181,245])
def test_parking_packet_layout_and_gear_are_explicit(gear,layout):
    packet=parking_packet(.4,.1,gear,gear in (1,3),layout)
    assert len(packet)==(55 if layout==181 else 59)
    assert packet[30]==2 and packet[31]==gear
    assert valid_road_packet(packet)==(gear==4)
    if gear==2:
        assert struct.unpack_from('<f',packet,33)[0]>0  # Positive magnitude with R gear.


def test_parking_codec_keeps_existing_forward_protocol_identical():
    from morai_vehicle_interface.vehicle_command_bridge import control_packet
    assert parking_packet(.5,.1,4,False,245)==control_packet(.5,.1,False,245)
    bad=bytearray(parking_packet(.5,0,4,False,245));bad[31]=2
    assert not valid_road_packet(bytes(bad))
    with pytest.raises(ValueError):parking_packet(-.5,0,2,False,245)


def calibration_profile(tmp_path):
    sensor=tmp_path/'sensor.json';sensor.write_text('{}')
    fit=np.array([[0,0],[200,0],[400,0],[0,300],[200,300],[400,300]],float)
    validation=np.array([[50,50],[150,240],[280,150],[350,200]],float)
    transform=lambda p:p*.01+[-6,-1.5]
    result=fit_camera_calibration(sensor,'right',fit,transform(fit),validation,transform(validation),[0,0,-.4])
    output=tmp_path/'profile.json';output.write_text(json.dumps(result))
    return sensor,output,result


def test_camera_profile_needs_held_out_metric_validation_and_matching_sensor(tmp_path):
    sensor,path,data=calibration_profile(tmp_path);calib=CameraParkingCalibration(path)
    slot=dict(camera='right',polygon_image_px=[[0,0],[400,0],[400,300],[0,300]])
    corners=calib.corners(slot,data['sensor_sha256'],[0,0,-.4])
    assert corners==pytest.approx(np.array([[-6,-1.5],[-2,-1.5],[-2,1.5],[-6,1.5]]),abs=1e-5)
    with pytest.raises(ValueError):calib.corners(slot,'wrong',[0,0,-.4])
    with pytest.raises(ValueError):calib.corners(slot,data['sensor_sha256'],[0,0,-.1])
    data['cameras']['right']['validation']['max_error_m']=.3;path.write_text(json.dumps(data))
    with pytest.raises(ValueError):CameraParkingCalibration(path)


def test_calibrated_slots_require_observed_free_space_and_vehicle_fit(tmp_path):
    _,path,data=calibration_profile(tmp_path);calib=CameraParkingCalibration(path);grid=free_grid()
    grid.ground_plane=np.array([0,0,-.4]);pose_at=lambda stamp:np.zeros(3)
    # Expand the synthetic bay to 5.5 x 3 metres.
    slot=dict(id='a',camera='right',polygon_image_px=[[0,0],[550,0],[550,300],[0,300]],
              state='MARKING_CONFIRMED',extent_complete=True,input_stamp_sec=1.,observed_edges=[True]*4)
    payload=dict(sensor_sha256=data['sensor_sha256'],slots=[slot])
    candidates,reasons=calibrated_free_slots(payload,calib,pose_at,grid,ParkingVehicle(),1.1)
    assert candidates
    grid.data[:]=-1
    assert calibrated_free_slots(payload,calib,pose_at,grid,ParkingVehicle(),1.1)[0]==[]
    grid.data[:]=100
    assert 'SLOT_OCCUPIED' in calibrated_free_slots(payload,calib,pose_at,grid,ParkingVehicle(),1.1)[1]


def test_factory_camera_projection_uses_measured_ground_height(tmp_path):
    sensor=tmp_path/'sensor.json'
    sensor.write_text(json.dumps(dict(cameraList=[dict(m_SensorUniqueID=6,pos=dict(x=0,y=0,z=1),
        rot=dict(roll=0,pitch=30,yaw=0),cc=dict(cameraType=0,lensDistortion=[0,0,0],
        cameraResWidth=640,cameraResHeight=480,focalLengthpixel=320,principalPoint=dict(x=320,y=240)))])))
    calibration=SensorPresetCalibration(sensor)
    slot=dict(camera='right',polygon_image_px=[[320,240],[330,240],[330,250],[320,250]])
    plane0=calibration.corners(slot,calibration.sensor_hash,[0,0,0])
    lower=calibration.corners(slot,calibration.sensor_hash,[0,0,-.5])
    assert plane0[0,0]==pytest.approx(np.sqrt(3))
    assert lower==pytest.approx(plane0*1.5)


def test_real_status_layout_supplies_gear_and_geometry_without_breaking_state_parser():
    from morai_vehicle_interface.vehicle_state_publisher import parse_status
    data=bytearray(245);data[:11]=b'#MoraiInfo$';data[-2:]=b'\r\n'
    struct.pack_into('<I',data,11,245-29);data[36]=2
    struct.pack_into('<f',data,37,-1.8);struct.pack_into('<i',data,41,1)
    struct.pack_into('<6f',data,53,4.47,1.82,1.45,.88,2.7,.89)
    value=parse_status(data)
    assert value['speed']==pytest.approx(-.5)
    assert value['parking_telemetry']['gear']==2
    assert value['parking_telemetry']['wheelbase_m']==pytest.approx(2.7)
    struct.pack_into('<f',data,53,0.)
    value=parse_status(data)
    assert value is not None and value['parking_telemetry'] is None


def test_ros_preview_registers_entrance_but_never_sends_vehicle_packets(tmp_path):
    import rclpy
    from geometry_msgs.msg import PointStamped
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from morai_camera.parking_mission_node import ParkingMissionNode
    rclpy.init();sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.settimeout(.05)
    cfg=json.loads((Path(__file__).resolve().parents[1]/'config/auto_parking.json').read_text())
    sensor=tmp_path/'sensor.json';sensor.write_text(json.dumps(dict(Lidar3DList=[dict(
        pos=dict(x=1.066,y=-.005,z=1.535),rot=dict(roll=0,pitch=0,yaw=0))])))
    cfg.update(entrance_file=str(tmp_path/'entrance.json'),calibration_file=str(tmp_path/'none.json'),
               navigate_to_entrance=False,sensor_file=str(sensor),use_simulator_sensor_preset=False)
    config=tmp_path/'config.json';config.write_text(json.dumps(cfg))
    node=ParkingMissionNode(config,drive=False,proxy_port=0,command_port=sink.getsockname()[1])
    try:
        state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=node.get_clock().now().to_msg()
        state.pose.orientation.w=1.;state.map_id=1;state.status=state.VALID;state.status_packet_length=245
        node.on_state(state)
        entrance=PointStamped();entrance.header=state.header;entrance.point.x=1.;entrance.point.y=1.
        node.on_entrance(entrance);node.tick()
        assert json.loads((tmp_path/'entrance.json').read_text())['xy']==[1.,1.]
        assert node.sender is None
        with pytest.raises(TimeoutError):sink.recvfrom(1024)
    finally:node.destroy_node();sink.close();rclpy.shutdown()


def test_isolated_ros_geofence_switches_mode_without_actuator_output(tmp_path):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import String
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from morai_camera.parking_mission_node import ParkingMissionNode
    cfg=json.loads((Path(__file__).resolve().parents[1]/'config/auto_parking.json').read_text())
    sensor=tmp_path/'sensor.json';sensor.write_text(json.dumps(dict(Lidar3DList=[dict(
        pos=dict(x=1.066,y=-.005,z=1.535),rot=dict(roll=0,pitch=0,yaw=0))])))
    cfg.update(sensor_file=str(sensor),use_simulator_sensor_preset=False,
               entrance_file=str(tmp_path/'entrance.json'),calibration_file=str(tmp_path/'none'),navigate_to_entrance=False)
    config=tmp_path/'config.json';config.write_text(json.dumps(cfg))
    rclpy.init();mission=ParkingMissionNode(config,False,0);probe=rclpy.create_node('parking_private_probe')
    states=probe.create_publisher(CmdAndPoseVel,'/vehicle/state',1)
    entry=probe.create_publisher(PointStamped,'/parking/entrance',1)
    observations=[];sub=probe.create_subscription(String,'/parking/mission_status',lambda m:observations.append(json.loads(m.data)),1)
    executor=SingleThreadedExecutor();executor.add_node(mission);executor.add_node(probe)
    try:
        deadline=time.monotonic()+4;sent=False;last=0.
        while time.monotonic()<deadline:
            if time.monotonic()-last>.05:
                state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=probe.get_clock().now().to_msg()
                state.pose.orientation.w=1.;state.map_id=1;state.status=state.VALID;state.status_packet_length=245
                states.publish(state);last=time.monotonic()
            executor.spin_once(timeout_sec=.01)
            if mission.state is not None and not sent and entry.get_subscription_count()>0:
                point=PointStamped();point.header=state.header;point.point.x=1.;entry.publish(point);sent=True
            if observations and observations[-1]['mode']=='SEARCH':break
        assert observations[-1]['mode']=='SEARCH' and not observations[-1]['drive_enabled']
        assert mission.sender is None
        assert (tmp_path/'entrance.json').exists()
    finally:
        executor.shutdown();mission.destroy_node();probe.destroy_node();rclpy.shutdown()


def test_single_writer_ignores_road_intent_after_handoff_and_brakes_on_exit(tmp_path):
    import rclpy
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from morai_camera.parking_mission_node import ParkingMissionNode
    cfg=json.loads((Path(__file__).resolve().parents[1]/'config/auto_parking.json').read_text())
    sensor=tmp_path/'sensor.json';sensor.write_text(json.dumps(dict(Lidar3DList=[dict(
        pos=dict(x=1.066,y=-.005,z=1.535),rot=dict(roll=0,pitch=0,yaw=0))])))
    cfg.update(sensor_file=str(sensor),use_simulator_sensor_preset=False,
        entrance_file=str(tmp_path/'entrance.json'),calibration_file=str(tmp_path/'none'),navigate_to_entrance=False)
    path=tmp_path/'config.json';path.write_text(json.dumps(cfg));rclpy.init()
    node=ParkingMissionNode(path,False,0)
    class CapturedSender:
        def __init__(self):self.packets=[]
        def sendto(self,packet,destination):self.packets.append(packet)
        def close(self):pass
    capture=CapturedSender();node.sender=capture;node.drive=True;node.bridge_verified=False
    try:
        state=CmdAndPoseVel();state.header.frame_id='mgeo_local';state.header.stamp=node.get_clock().now().to_msg()
        state.pose.orientation.w=1.;state.map_id=1;state.status=state.VALID;state.status_packet_length=245;node.on_state(state)
        node.proxy_packet=parking_packet(.5,0,4,False,245);node.proxy_seen=time.monotonic()
        node.tick();assert capture.packets==[]  # No verified proxy, no authority.
        node.bridge_verified=True;node.tick()
        assert capture.packets[-1]==node.proxy_packet
        node.mission.phase='ENTRY_BRAKE';node.tick()
        assert capture.packets[-1][32]==1  # Full brake replaces road velocity.
        before=len(capture.packets);node.destroy_node()
        assert len(capture.packets)==before+3 and all(p[32]==1 for p in capture.packets[-3:])
        node=None
    finally:
        if node is not None:node.destroy_node()
        rclpy.shutdown()
