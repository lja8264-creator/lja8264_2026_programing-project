#!/usr/bin/env python3
"""Read the exact parking MarkerArray consumed by RViz. Never commands vehicles."""
import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from visualization_msgs.msg import MarkerArray
from vehicle_state_interface_msgs.msg import CmdAndPoseVel
from std_msgs.msg import String


def marker_dict(m):
    p=m.pose.position;q=m.pose.orientation
    return dict(frame=m.header.frame_id,stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,
                ns=m.ns,id=m.id,type=m.type,action=m.action,
                position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w],
                scale=[m.scale.x,m.scale.y,m.scale.z],color=[m.color.r,m.color.g,m.color.b,m.color.a],
                points=[[p.x,p.y,p.z] for p in m.points])


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--seconds',type=float,default=5.)
    parser.add_argument('--output',default='rear_parking/reports/rviz_parking_snapshot.json');a=parser.parse_args()
    rclpy.init();node=Node('rear_parking_rviz_reader');samples={};counts={};subs=[]
    def record(name,msg):
        counts[name]=counts.get(name,0)+1
        if isinstance(msg,MarkerArray):samples[name]=[marker_dict(m) for m in msg.markers]
        elif isinstance(msg,String):
            try:samples[name]=json.loads(msg.data)
            except ValueError:pass
        else:
            p=msg.pose.position;q=msg.pose.orientation
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            samples[name]=dict(frame=msg.header.frame_id,status=msg.status,stamp=stamp,
                    age_s=node.get_clock().now().nanoseconds/1e9-stamp,
                    position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w],speed_mps=msg.twist.linear.x,map_id=msg.map_id)
    latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for name in ('/parking/paint_map','/map_scene/vehicle'):
        subs.append(node.create_subscription(MarkerArray,name,lambda m,name=name:record(name,m),latch))
    for name,typ in (('/vehicle/state',CmdAndPoseVel),('/vehicle/parking_telemetry',String),('/parking/mission_status',String)):
        subs.append(node.create_subscription(typ,name,lambda m,name=name:record(name,m),10))
    deadline=time.monotonic()+a.seconds
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    report=dict(vehicle_commands_sent=False,counts=counts,topics=samples)
    Path(a.output).parent.mkdir(parents=True,exist_ok=True);Path(a.output).write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(output=a.output,counts=counts,paint_groups=[dict(ns=m['ns'],points=len(m['points']),scale=m['scale']) for m in samples.get('/parking/paint_map',[])]),indent=2))
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
