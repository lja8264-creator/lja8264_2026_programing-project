"""ROS serialization of the exact current occupancy used by local execution."""
import math
import numpy as np
from rclpy.time import Time
from geometry_msgs.msg import Point
from vehicle_state_interface_msgs.msg import TrackedObstacles,TrackedObstacle
from morai_common.occupancy import stamp_seconds
from .candidate_collision import occupied_polygon


def occupancy_message(objects,stamp,frame,map_id,now):
    msg=TrackedObstacles();msg.header.frame_id=frame;msg.header.stamp=stamp;msg.map_id=map_id;msg.valid=True;msg.status='SCAN_TIME_EXECUTION_OCCUPANCY'
    age=now-stamp_seconds(stamp)
    for ident,obj in enumerate(objects):
        item=TrackedObstacle();item.id=ident;item.source_id=int(obj.get('source_id',obj.get('id',ident)))
        velocity=np.asarray(obj.get('velocity',[0.,0.]),float);size=np.asarray(obj['size']);center=np.asarray(obj['center'])
        rate=float(obj.get('velocity_uncertainty',0.));turn=float(obj.get('turn_rate',0.))
        growth=rate+abs(turn)*float(np.linalg.norm(size[:2]))/2
        source=dict(obj,extra_padding=max(0.,obj.get('extra_padding',0.)-age*growth))
        polygon=occupied_polygon(source)-velocity*age
        item.pose.position=Point(x=float(center[0]-velocity[0]*age),y=float(center[1]-velocity[1]*age),z=float(center[2]))
        item.pose.orientation.z=math.sin(obj['yaw']/2);item.pose.orientation.w=math.cos(obj['yaw']/2)
        item.size.x=float(size[0]);item.size.y=float(size[1]);item.size.z=float(size[2])
        item.velocity.x=float(velocity[0]);item.velocity.y=float(velocity[1]);item.motion_verified=bool(np.linalg.norm(velocity)>0)
        item.velocity_uncertainty_mps=rate;item.turn_rate_rps=turn
        seen=obj.get('last_observed');item.last_observed_stamp=stamp if seen is None or abs(seen-stamp_seconds(stamp))<1e-6 else Time(seconds=float(seen)).to_msg()
        item.occupied_footprint=[Point(x=float(x),y=float(y)) for x,y in polygon]
        msg.objects.append(item)
    return msg
