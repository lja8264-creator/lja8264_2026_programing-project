"""Explicit synthetic front-swing fixture, in metres and radians."""
import numpy as np
from morai_camera.parking_grid import ParkingGrid, ParkingVehicle
from morai_camera.parking_planner import ParkingPath, integrate
from morai_camera.parking_rejoin import Rejoin


def test_rear_axle_clear_but_front_swing_and_rejoin():
    vehicle=ParkingVehicle()
    grid=ParkingGrid(np.zeros((200,240),np.int8),[-12,-10],.05,0,0)
    # Local grid origin chosen to cover the nominal path and both front corners.
    grid.origin=np.array([-4.,-5.])
    path=ParkingPath(np.column_stack((np.linspace(2.25,-1.35,37),np.zeros((37,2)))),-np.ones(37),0.)
    monitor=Rejoin(path,vehicle)
    skew=np.array([2.05,.26,-.15])
    arc=integrate(skew,-vehicle.max_steer,-.9,vehicle.wheelbase)
    corner=vehicle.body_footprint(arc[-1])[0]
    x,y=grid.pixels([corner])[0]
    grid.data[y,x]=100
    assert grid.pose_clear(skew,vehicle)
    assert not grid.sweep_clear(np.vstack((skew,arc)),vehicle)
    aligned=path.poses[0]
    distant=np.array([4.,1.,-.3])
    scores=[monitor.probe(p,grid) for p in (skew,aligned,distant)]
    print('synthetic Q and join',scores)
    assert scores[1][1] and not scores[0][1] and not scores[2][1]
    assert scores[1][0]>max(scores[0][0],scores[2][0])
    left=monitor.observation(skew,0.,2,grid)
    grid.data[:]=0
    cell=grid.pixels([skew[:2]+[0,-2.]])[0]
    grid.data[cell[1]-2:cell[1]+3,cell[0]-2:cell[0]+3]=100
    assert not np.array_equal(left,monitor.observation(skew,0.,2,grid))
