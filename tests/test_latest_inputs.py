"""Fresh input ingestion must continue while one planning cycle is busy."""
import threading,time
import rclpy
from rclpy.executors import MultiThreadedExecutor
from vehicle_state_interface_msgs.msg import CmdAndPoseVel
from morai_navigation.latest_inputs import LatestInputs
from morai_navigation.lattice_route_planner import LatticeRoutePlanner


def test_coalescing_keeps_scan_pose_history_and_original_receive_times():
    box=LatestInputs(pose_history=3)
    box.put('raw','old',1.);box.put('pose','a',1.1);box.put('state','old',1.2)
    box.put('pose','b',1.3);box.put('raw','latest',1.4);box.put('pose','c',1.5)
    box.put('state','latest',1.6);box.put('pose','d',1.7)
    entries=box.take()
    assert [(key,msg,rx) for _,key,msg,rx in entries]==[
        ('pose','b',1.3),('raw','latest',1.4),('pose','c',1.5),('state','latest',1.6),('pose','d',1.7)]
    assert not box.take()


def test_ros_input_callback_is_not_blocked_by_busy_planning_group():
    rclpy.init();n=LatticeRoutePlanner();sender=rclpy.create_node('mailbox_test_sender')
    executor=MultiThreadedExecutor(num_threads=2);executor.add_node(n);executor.add_node(sender)
    entered=threading.Event();release=threading.Event()
    def slow_cycle():
        entered.set();release.wait(3.)
    timer=n.create_timer(.02,slow_cycle)
    pub=sender.create_publisher(CmdAndPoseVel,'/vehicle/state',1)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    try:
        assert entered.wait(2.)
        msg=CmdAndPoseVel();msg.map_id=12345
        begin=time.monotonic();received=False
        while time.monotonic()-begin<2.:
            pub.publish(msg);time.sleep(.02)
            with n.input_mailbox.lock:
                sample=n.input_mailbox.latest.get('state')
                received=sample is not None and sample[2].map_id==12345
            if received:break
        assert received,'Input callback waited for route calculation to finish'
        assert n.state is None,'Input callback mutated the frozen planning snapshot'
        assert n.count_publishers('/vehicle/control_cmd')==0
    finally:
        release.set();n.destroy_timer(timer);executor.shutdown(timeout_sec=3.);thread.join(timeout=3.)
        n.destroy_node();sender.destroy_node();rclpy.shutdown()
