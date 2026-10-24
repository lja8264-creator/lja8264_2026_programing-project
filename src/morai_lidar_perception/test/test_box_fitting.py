import math
import numpy as np
from morai_lidar_perception.box_fitting import fit_observed_box
from morai_lidar_perception.obstacle_tracking import axis_difference


def test_observed_perpendicular_faces_recover_rotated_rectangle():
    yaw=.37;c,s=math.cos(yaw),math.sin(yaw)
    x=np.linspace(-2,2,100);y=np.linspace(-1,1,80)
    xy=np.vstack([np.column_stack([x,np.ones(len(x))]),np.column_stack([np.full(len(y),2.),y])])
    xy=xy@np.array([[c,s],[-s,c]])+[10,5]
    p=np.column_stack([xy,np.linspace(.2,1.7,len(xy))])
    center,size,q=fit_observed_box(p,prior_yaw=yaw+.6)
    angle=2*math.atan2(q[2],q[3])
    assert abs(axis_difference(angle,yaw))<math.radians(3)
    assert np.allclose(size[:2],[4,2],atol=.15)
    axes=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
    local=(p[:,:2]-center[:2])@axes
    assert np.all(abs(local)<=size[:2]/2+1e-6)


def test_uncertain_display_fits_observations_instead_of_wrong_model():
    from morai_lidar_perception.map_obstacle_view import MapObstacleView
    from visualization_msgs.msg import Marker
    from builtin_interfaces.msg import Time
    yaw=.3;xy=np.array([[x,y] for x in (-2,2) for y in (-1,1)])
    c,s=math.cos(yaw),math.sin(yaw);xy=xy@np.array([[c,s],[-s,c]])+[10,0]
    p=np.vstack([np.column_stack([xy,np.full(4,z)]) for z in (.2,1.7)])
    class Capture:
        def publish(self,m):self.msg=m
    v=MapObstacleView.__new__(MapObstacleView);v.frame='mgeo_local';v.labels=False;v.previous_keys=set();v.retired={};v.boxes_pub=Capture()
    v.publish_tracks([dict(id=1,center=np.array([10.,0.,1.]),size=np.array([7.,3.,1.5]),yaw=1.1,
                          support_points=p,heading_uncertain=True,pillar=False,structure=False)],Time())
    m=[m for m in v.boxes_pub.msg.markers if m.action==Marker.ADD][0]
    assert m.type==Marker.CUBE
    assert abs(axis_difference(2*math.atan2(m.pose.orientation.z,m.pose.orientation.w),yaw))<.05
    assert abs(m.scale.x-4)<.1 and abs(m.scale.y-2)<.1


def test_brief_miss_preserves_render_geometry_and_fades_gradually():
    from morai_lidar_perception.map_obstacle_view import MapObstacleView
    from visualization_msgs.msg import Marker
    from builtin_interfaces.msg import Time
    class Capture:
        def publish(self,m):self.msg=m
    v=MapObstacleView.__new__(MapObstacleView);v.frame='mgeo_local';v.labels=False;v.previous_keys=set();v.retired={};v.boxes_pub=Capture()
    p=np.array([[x,y,z] for x in (8,12) for y in (-1,1) for z in (.2,1.7)])
    track=dict(id=1,center=np.array([10.,0.,1.]),size=np.array([7.,3.,1.5]),yaw=1.1,
               support_points=p,heading_uncertain=True,pillar=False,structure=False,render_cache={})
    v.publish_tracks([track],Time());first=v.boxes_pub.msg.markers[0]
    track.update(coasting=True,observation_age=.1)
    v.publish_tracks([track],Time());miss=v.boxes_pub.msg.markers[0]
    assert miss.type==Marker.CUBE and miss.scale==first.scale and miss.pose==first.pose
    assert .8<miss.color.a/first.color.a<1.
