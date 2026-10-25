import math
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from vehicle_state_interface_msgs.msg import RoutePlan
from visualization_msgs.msg import Marker
from morai_lidar_perception.route_display import intersects_route
from morai_lidar_perception.map_obstacle_view import MapObstacleView


def test_segments_and_full_rotated_footprint_not_only_centers():
    route=np.array([[-20.,0.],[20.,0.]])
    assert intersects_route([0,0,0],[1,1,2],0,route,2)
    assert intersects_route([0,4,0],[10,1,2],math.pi/2,route,2)
    assert intersects_route([0,2.5,0],[1,1,2],0,route,2)
    assert not intersects_route([0,8,0],[4,2,2],0,route,2)
    assert intersects_route([0,0,0],[1,1,2],0,np.array([[0.,0.],[0.,0.]]),2)


class Publisher:
    def publish(self,msg):self.message=msg


def view():
    v=MapObstacleView.__new__(MapObstacleView)
    v.frame='map';v.map_id=1;v.route_filter=True;v.route_half_width=2.
    v.previous_keys=set();v.retired={};v.boxes_pub=Publisher()
    v.outlines=False;v.labels=False;v.route_snapshot=None
    return v


def track(ident,y,structure):
    return {'id':ident,'center':np.array([0.,float(y),1.]),'size':np.array([4.,2.,2.]),
            'yaw':0.,'structure':structure}


def route(v,map_id=1,frame='map',empty=False):
    msg=RoutePlan();msg.header.frame_id=frame;msg.map_id=map_id
    for x in ([] if empty else [-20.,20.]):
        p=PoseStamped();p.pose.position.x=x;msg.poses.append(p)
    v.on_route(msg)


def test_hide_only_offroute_structures_keep_blocking_wall_and_car_and_delete_old_marker():
    v=view();tracks=[track(1,0,True),track(2,8,True),track(3,8,False)]
    v.publish_tracks(tracks,Time())
    assert len(v.boxes_pub.message.markers)==3  # no route -> fail open
    route(v);v.publish_tracks(tracks,Time())
    markers=v.boxes_pub.message.markers
    assert {m.id for m in markers if m.action==Marker.ADD}=={10,30}
    assert any(m.id==20 and m.action==Marker.DELETE for m in markers)
    assert v.hidden_offroute_structures==1
    route(v,empty=True);v.publish_tracks(tracks,Time())
    assert len([m for m in v.boxes_pub.message.markers if m.action==Marker.ADD])==3


def test_invalid_or_other_map_route_never_hides_structures():
    v=view();tracks=[track(2,8,True)]
    for args in ({'frame':'wrong'},{'map_id':2}):
        route(v,**args);v.publish_tracks(tracks,Time())
        assert any(m.action==Marker.ADD for m in v.boxes_pub.message.markers)
        assert v.hidden_offroute_structures==0
