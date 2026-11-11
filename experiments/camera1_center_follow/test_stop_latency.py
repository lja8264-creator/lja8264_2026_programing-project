"""Regression for 0.5s camera/20Hz command timer races; no live packets."""
import importlib.util
import json
import time
from pathlib import Path
from types import SimpleNamespace
from threading import Event

import pytest
from rclpy.time import Time
from vehicle_state_interface_msgs.msg import CmdAndPoseVel

from app import Actuator
from camera5_node import Camera5LaneNode
from test_center_follow import isolated_ros,args


class Capture:
    def __init__(self):self.messages=[]
    def publish(self,msg):self.messages.append(json.loads(msg.data))


def setup_actor(a,now,command_camera,current_camera):
    a.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now))
    a.state=CmdAndPoseVel();a.state.map_id=1
    a.state.header.stamp=Time(seconds=now).to_msg();a.state.twist.linear.x=2.
    a.command=dict(stamp_s=now-.05,lane_stamp_s=command_camera,map_id=1,
        active=True,stop=False,target_mps=3.,angle_rad=.02)
    a.command_rx=time.monotonic();a.session=True
    a.assessment=lambda:(dict(stamp=current_camera),dict(target_mps=4.,angle=-.05))
    a.count_publishers=lambda topic:1
    a.status=Capture();a.sent=[]
    a.send=lambda *values,**kwargs:a.sent.append((values,kwargs))
    a.last_actuation=time.monotonic()-.05


def test_recorded_timer_boundary_stops_old_actor_but_new_actor_tracks(isolated_ros,tmp_path):
    # Saved 03:14:23 stop: old command used 0862.528, controller's next
    # tick already had the new 0862.851 observation. Model actuator at +0.52s.
    spec=importlib.util.spec_from_file_location('before_stop_fix',
        Path(__file__).parent/'verification/stop_latency_fix/before/app.py')
    before=importlib.util.module_from_spec(spec);spec.loader.exec_module(before)
    old=before.Actuator(args(tmp_path));new=Actuator(args(tmp_path))
    stamp=1794420862.5284226;now=stamp+.52
    try:
        for actor in (old,new):
            setup_actor(actor,now,stamp,1794420862.8514931);actor.tick()
        assert old.latched and old.status.messages[-1]['reason']=='COMMAND_CAMERA_STALE'
        assert new.session and not new.latched
        status=new.status.messages[-1]
        assert status['reason']=='TRACK'and status['command_camera_superseded']
        assert new.sent[-1][0][2]is False
        assert new.sent[-1][0][1]<0  # follows current observed turn, not old angle
    finally:old.destroy_node();new.destroy_node()


@pytest.mark.parametrize('fault',['no_new_observation','expired_current','expired_when_issued','future_camera','controller_timeout'])
def test_new_observation_cannot_bypass_camera_or_command_watchdog(isolated_ros,tmp_path,fault):
    a=Actuator(args(tmp_path));now=1000.52
    try:
        setup_actor(a,now,1000.,1000.3)
        if fault=='no_new_observation':a.assessment=lambda:(dict(stamp=1000.),dict(target_mps=4.,angle=0.))
        elif fault=='expired_current':a.assessment=lambda:(dict(stamp=1000.01),dict(target_mps=4.,angle=0.))
        elif fault=='expired_when_issued':a.command['lane_stamp_s']=999.9
        elif fault=='future_camera':a.command['lane_stamp_s']=1000.5
        elif fault=='controller_timeout':a.command_rx=time.monotonic()-.2
        a.tick()
        assert a.latched and not a.status.messages[-1]['sending_motion']
        assert a.status.messages[-1]['reason']!='TRACK'
        assert a.sent[-1]==((),{})
    finally:a.destroy_node()


def test_camera_status_uses_capture_deadline_without_extending_it(isolated_ros):
    node=Camera5LaneNode();capture=Capture();node.result=capture
    now=[1000.4];node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now[0]))
    try:
        node.last_rx=time.monotonic()-.35;node.last_source_stamp=1000.
        node.check_stale();assert not capture.messages
        now[0]=1000.51;node.check_stale()
        assert capture.messages[-1]['status']=='STALE'
        node.check_stale();assert len(capture.messages)==1
    finally:node.destroy_node()


def test_slow_visualization_has_one_pending_job_without_blocking_capture(isolated_ros):
    from sensor_msgs.msg import Image
    import numpy as np
    node=Camera5LaneNode();release=Event();capture=Capture()
    class PictureCapture:
        def __init__(self,subscribers):self.subscribers=subscribers;self.messages=[]
        def get_subscription_count(self):return self.subscribers
        def publish(self,msg):self.messages.append(msg)
    node.metric_pub=PictureCapture(1);node.metric_masks_pub=PictureCapture(0);node.windows_pub=PictureCapture(0)
    node.detector=SimpleNamespace(last_overlay=np.zeros((4,4,3),np.uint8),projection=SimpleNamespace())
    def blocked_render(snapshot,header,needs):
        release.wait(2.)
        return header,snapshot.last_overlay,(snapshot.last_overlay,None,None)
    node.build_visualization=blocked_render
    try:
        node.schedule_visualization(Image().header);first=node.visual_future
        assert first is not None and not first.done()
        node.last_metric_at=0.;node.schedule_visualization(Image().header)
        assert node.visual_future is first  # no growing queue of old frames
        release.set();first.result(timeout=2.);node.flush_visualization()
        assert node.visual_future is None and len(node.metric_pub.messages)==1
    finally:release.set();node.destroy_node()
