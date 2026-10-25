"""Road-buffer overlap must not display extended wafer-thin surface boxes."""
import numpy as np
from geometry_msgs.msg import Point,TransformStamped
from vehicle_state_interface_msgs.msg import LidarObstacle,LidarObstacles
from morai_lidar_perception.map_obstacle_view import MapObstacleView

class Road:
    def intersects(self,points):return True

def observed(length,width,height,low=True):
    obj=LidarObstacle();obj.low_surface_candidate=low
    obj.support_points=[Point(x=float(x+10),y=float(y),z=float(z))
        for x in (0,length) for y in (0,width) for z in (0,height)]
    return obj

def test_surface_overlapping_road_hidden_compact_obstacle_and_car_retained():
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=True;view.road_mask=Road()
    msg=LidarObstacles();msg.objects=[observed(5,1,.10),observed(.6,.5,.15),observed(4,1.8,1.5,False)]
    tf=TransformStamped();tf.transform.rotation.w=1.
    result=view.measurements(msg,tf)
    assert len(result)==2 and view.suppressed_count==1
    assert len(msg.objects)==3  # Raw perception remains available to planning.
    assert any(m['size'][2]>1 for m in result)
    view.suppress_low=False
    assert len(view.measurements(msg,tf))==3

def test_sloping_ground_patch_without_low_flag_not_drawn_as_wall():
    from morai_lidar_perception.structure_outline import ground_surface_patch
    x,y=np.meshgrid(np.linspace(5,11,10),np.linspace(-1,1,6))
    patch=np.column_stack([x.ravel(),y.ravel(),-.5+.04*x.ravel()])
    assert ground_surface_patch(patch)
    assert not ground_surface_patch(patch+[0,0,1.5])  # observed vehicle roof
    wall=patch.copy();wall[:,2]=np.linspace(-.4,2,len(wall))
    wall[:,1]=0
    assert not ground_surface_patch(wall)
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=True;view.road_mask=Road()
    obj=LidarObstacle();obj.support_points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in patch]
    msg=LidarObstacles();msg.objects=[obj]
    tf=TransformStamped();tf.transform.rotation.w=1.
    assert view.measurements(msg,tf)==[]
    assert view.suppressed_count==1

def test_wall_outline_keeps_vertical_support_after_xy_deduplication():
    from morai_lidar_perception.structure_outline import wall_segments
    x=np.linspace(0,5,40)
    wall=np.vstack([np.column_stack([x,np.zeros(len(x)),np.full(len(x),z)]) for z in (0.,2.)])
    lines=wall_segments(wall)
    assert lines and all(z1-z0>=1.9 for _,_,z0,z1 in lines)
    assert wall_segments(wall[:40])==[]

def test_small_ground_ring_scrap_hidden_but_low_volume_retained():
    from morai_lidar_perception.structure_outline import ground_surface_patch
    x=np.linspace(8,8.95,12)
    scrap=np.column_stack([x,np.zeros(len(x)),-.05+.014*(x-8)/.95])
    assert ground_surface_patch(scrap)
    assert not ground_surface_patch(scrap+[0,0,1.])
    # Compact solid object with an actually measured 15cm vertical extent.
    solid=np.array([[x,y,z] for x in (8,8.6) for y in (0,.5) for z in (-.4,-.25)])
    assert not ground_surface_patch(solid)
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=True;view.road_mask=Road()
    obj=LidarObstacle();obj.low_surface_candidate=True
    obj.support_points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in scrap]
    msg=LidarObstacles();msg.objects=[obj]
    tf=TransformStamped();tf.transform.rotation.w=1.
    assert view.measurements(msg,tf)==[]

def test_inclined_single_ring_ground_scrap_has_no_arbitrary_plane_normal():
    from morai_lidar_perception.structure_outline import ground_surface_patch
    x=np.linspace(8,8.7,12)
    p=np.column_stack([x,np.zeros(len(x)),-.35+.09*(x-8)])
    assert ground_surface_patch(p)
    assert not ground_surface_patch(p+[0,0,1.5])

def test_triangular_low_surface_uses_only_real_points_not_rectangular_volume():
    from visualization_msgs.msg import Marker
    from builtin_interfaces.msg import Time
    class Publisher:
        def publish(self,m):self.message=m
    view=MapObstacleView.__new__(MapObstacleView)
    view.frame='map';view.previous_keys=set();view.retired={};view.boxes_pub=Publisher()
    points=np.array([[0.,0.,0.],[4.,0.,0.],[0.,4.,0.]])
    track={'id':1,'center':np.array([2.,2.,0.]),'size':np.array([4.,4.,.2]),'yaw':0.,'surface_only':True,'support_points':points}
    view.publish_tracks([track],Time())
    markers=view.boxes_pub.message.markers
    assert len(markers)==1 and markers[0].type==Marker.POINTS
    assert len(markers[0].points)==3
    assert not any(m.type in (Marker.CUBE,Marker.LINE_LIST) for m in markers)

def test_thin_observation_without_surface_flag_never_requires_filled_box():
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=False;view.road_mask=Road()
    obj=observed(.8,.5,.15,False)
    msg=LidarObstacles();msg.objects=[obj]
    tf=TransformStamped();tf.transform.rotation.w=1.
    rows=view.measurements(msg,tf)
    assert len(rows)==1 and rows[0]['surface_only']

def test_thin_distant_elevated_returns_keep_obstacle_box():
    from builtin_interfaces.msg import Time
    from visualization_msgs.msg import Marker
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=True;view.road_mask=Road()
    view.frame='map';view.previous_keys=set();view.retired={};view.labels=True
    class Publisher:
        def publish(self,m):self.message=m
    view.boxes_pub=Publisher()
    obj=observed(.8,.5,.015,False)
    for p in obj.support_points:p.x+=30.;p.z+=1.
    msg=LidarObstacles();msg.objects=[obj]
    tf=TransformStamped();tf.transform.rotation.w=1.
    rows=view.measurements(msg,tf)
    assert len(rows)==1 and not rows[0]['surface_only']
    assert rows[0]['partial_observation']
    rows[0]['id']=1
    measured_height=rows[0]['size'][2]
    view.publish_tracks(rows,Time())
    cubes=[m for m in view.boxes_pub.message.markers if m.type==Marker.CUBE and m.action==Marker.ADD]
    assert len(cubes)==1 and cubes[0].scale.z>=.25
    assert rows[0]['size'][2]==measured_height  # display thickness never enters geometry
    assert any('partial' in m.text for m in view.boxes_pub.message.markers if m.type==Marker.TEXT_VIEW_FACING)
    assert not any(m.ns=='low_surface_returns' for m in view.boxes_pub.message.markers)

def test_three_point_far_ring_keeps_partial_box_after_confirmation():
    from morai_lidar_perception.obstacle_tracking import ObstacleTracker
    from builtin_interfaces.msg import Time
    from visualization_msgs.msg import Marker
    view=MapObstacleView.__new__(MapObstacleView);view.suppress_low=True;view.road_mask=Road()
    view.frame='map';view.previous_keys=set();view.retired={};view.labels=False
    class Publisher:
        def publish(self,m):self.message=m
    view.boxes_pub=Publisher()
    obj=LidarObstacle();obj.point_count=3
    obj.support_points=[Point(x=x,y=0.,z=1.) for x in (45.,45.3,45.6)]
    msg=LidarObstacles();msg.objects=[obj]
    tf=TransformStamped();tf.transform.rotation.w=1.
    rows=view.measurements(msg,tf);tracker=ObstacleTracker(min_hits=2)
    assert tracker.update(rows,1.)==[]
    shown=tracker.update(rows,1.1)
    view.publish_tracks(shown,Time(sec=1,nanosec=100000000))
    active=[m for m in view.boxes_pub.message.markers if m.action==Marker.ADD]
    assert len(active)==1 and active[0].type==Marker.CUBE
    assert active[0].scale.z>=.25
