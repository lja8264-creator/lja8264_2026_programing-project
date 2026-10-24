import math
import numpy as np
from geometry_msgs.msg import Point,TransformStamped
from vehicle_state_interface_msgs.msg import LidarObstacles,LidarObstacle
from morai_lidar_perception.map_obstacle_view import MapObstacleView
from morai_lidar_perception.obstacle_tracking import ObstacleTracker
from morai_lidar_perception.target_motion import forecast


def vehicle_points(x):
    # Dense side/front/rear support: per-scan nearest-neighbor motion can be tiny.
    a=np.column_stack([np.linspace(x-2,x+2,60),np.full(60,-1.)])
    b=np.column_stack([np.linspace(x-2,x+2,60),np.full(60,1.)])
    c=np.column_stack([np.full(30,x-2),np.linspace(-1,1,30)])
    d=np.column_stack([np.full(30,x+2),np.linspace(-1,1,30)])
    xy=np.vstack([a,b,c,d])
    return np.vstack([np.column_stack([xy,np.full(len(xy),z)]) for z in (.2,1.7)])


def converted(view,world,ego,yaw):
    c,s=math.cos(yaw),math.sin(yaw);rotation=np.array([[c,-s],[s,c]])
    local=world.copy();local[:,:2]=(world[:,:2]-ego[:2])@rotation
    msg=LidarObstacles();obj=LidarObstacle();obj.support_points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in local];msg.objects=[obj]
    tf=TransformStamped();tf.transform.translation.x=float(ego[0]);tf.transform.translation.y=float(ego[1]);tf.transform.rotation.z=math.sin(yaw/2);tf.transform.rotation.w=math.cos(yaw/2)
    return view.measurements(msg,tf)[0]


def view():
    v=MapObstacleView.__new__(MapObstacleView);v.suppress_low=False;v.road_mask=None;v.outlines=True
    return v


def test_same_speed_ego_and_target_relative_position_constant_still_predicts():
    v=view();tracker=ObstacleTracker(min_hits=1,max_age=.9)
    for i in range(35):
        t=i*.1;ego=np.array([2*t,0.,0.]);world=vehicle_points(15+2*t)
        obs=converted(v,world,ego,0.)
        result=tracker.update([obs],1+t)[0]
    assert tracker.created==1 and result['motion_verified'],result.get('motion_reason')
    assert abs(result['velocity'][0]-2)<.25
    assert len(forecast(result))>=2


def test_translating_turning_ego_cannot_make_static_target_move_in_map():
    v=view();tracker=ObstacleTracker(min_hits=1,max_age=.9);world=vehicle_points(25)
    for i in range(35):
        t=i*.1;ego=np.array([4*t,2*t,0.]);obs=converted(v,world,ego,.25*t)
        assert np.allclose(obs['motion_center'][:2],[25.,0.],atol=.01)
        result=tracker.update([obs],1+t)[0]
    assert np.linalg.norm(result['velocity'][:2])<.02
    assert not result['motion_verified'] and not len(forecast(result))


def test_moving_target_is_predictable_with_translating_and_turning_ego():
    v=view();tracker=ObstacleTracker(min_hits=1,max_age=.9)
    for i in range(35):
        t=i*.1;obs=converted(v,vehicle_points(15+1.2*t),np.array([4*t,t,0.]),.2*t)
        result=tracker.update([obs],1+t)[0]
    assert result['motion_verified'],result.get('motion_reason')
    assert abs(result['velocity'][0]-1.2)<.2
    assert len(forecast(result))>=2


def test_view_dependent_vehicle_width_changes_do_not_disable_world_motion():
    v=view();tracker=ObstacleTracker(min_hits=1,max_age=.9)
    for i in range(40):
        t=i*.1;world=vehicle_points(15+2*t)
        # Visibility changes the fitted width despite a coherent world track.
        world[:,1]*=1. if i%8<4 else .65
        result=tracker.update([converted(v,world,np.array([3*t,0.,0.]),.1*t)],1+t)[0]
    assert result['motion_verified'],result.get('motion_reason')
    assert len(forecast(result))>=2
