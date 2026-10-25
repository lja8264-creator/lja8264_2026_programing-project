import math
import numpy as np
from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker
from morai_lidar_perception.static_walls import StaticWalls
from morai_lidar_perception.map_obstacle_view import MapObstacleView


def segment(a=(0,0),b=(6,0)):return (np.array(a,float),np.array(b,float),0.,2.)


def test_duplicate_segments_and_changing_object_ids_have_one_static_wall():
    walls=StaticWalls()
    for i in range(15):
        t=i*.1
        out=walls.update([(t,segment()),(t,segment((2,.04),(7,.04)))],t)
        assert len(out)==1
        assert out[0][0]==1
    # A repeat/preview cannot extend the last genuine observation time.
    assert len(walls.update([(1.4,segment())],2.))==1
    assert walls.update([(1.4,segment())],2.21)==[]


def test_corner_and_distinct_parallel_wall_not_merged():
    walls=StaticWalls()
    out=walls.update([(0.,segment()),(0.,segment((0,0),(0,5))),(0.,segment((0,1),(6,1)))],0.)
    assert len(out)==3
    assert all(z1-z0==2 for _,_,_,z0,z1 in out)


def test_far_map_coordinate_small_angle_update_does_not_rotate_about_origin():
    walls=StaticWalls();start=np.array([10000.,20000.])
    first=(start,start+[6,0],0.,2.)
    walls.update([(0.,first)],0.)
    for i in range(1,8):
        theta=math.radians(.8*(-1)**i);v=np.array([math.cos(theta),math.sin(theta)])
        center=start+[3,0]
        out=walls.update([(i*.1,(center-3*v,center+3*v,0.,2.))],i*.1)
        assert len(out)==1
        _,a,b,_,_=out[0]
        assert abs(((a+b)/2)[1]-20000)<.05


class Publisher:
    def publish(self,m):self.message=m


def render_view():
    v=MapObstacleView.__new__(MapObstacleView);v.frame='map';v.route_filter=False
    v.previous_keys=set();v.retired={};v.boxes_pub=Publisher();v.labels=False;v.outlines=True
    return v


def track(ident,segments):
    return {'id':ident,'center':np.array([3.,0.,1.]),'size':np.array([6.,1.,2.]),'yaw':0.,
            'structure':True,'display_kind':'structure','support_points':np.array([[0.,0.,0.],[6.,0.,2.]]),
            'wall_segments':segments,'last_seen':1.}


def test_no_fallback_cuboid_and_no_overlap_from_two_object_tracks():
    v=render_view();v.publish_tracks([track(10,[])],Time(sec=1))
    active=[m for m in v.boxes_pub.message.markers if m.action==Marker.ADD]
    assert len(active)==1 and active[0].type==Marker.POINTS
    v.publish_tracks([track(10,[segment()]),track(11,[segment((2,.03),(7,.03))])],Time(sec=1))
    active=[m for m in v.boxes_pub.message.markers if m.action==Marker.ADD]
    assert len(active)==1 and active[0].type==Marker.LINE_LIST
    assert len(active[0].points)==8  # one observed wall face, never 24-edge cuboid

def test_short_partial_wall_keeps_existing_wall_representation():
    v=render_view();v.publish_tracks([track(10,[segment()])],Time(sec=1))
    partial=track(11,[segment((1,.03),(3,.03))])
    partial['structure']=False;partial['display_kind']='box';partial['last_seen']=1.1
    v.publish_tracks([partial],Time(sec=1,nanosec=100000000))
    active=[m for m in v.boxes_pub.message.markers if m.action==Marker.ADD]
    assert len(active)==1 and active[0].ns=='structure_outlines'
    assert len(active[0].points)==8
