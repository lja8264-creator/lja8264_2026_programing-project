"""A rolling search miss is not permission to erase a still-valid world path."""
import copy
from geometry_msgs.msg import Point,Vector3
from vehicle_state_interface_msgs.msg import TrackedObstacle
from test_local_path_executor import executor


def test_advisory_length_matches_rolling_speed_policy_without_mutating_legacy_config():
    from types import SimpleNamespace
    from test_rolling_route_core import scene
    from morai_navigation.lattice_route_planner import LatticeRoutePlanner
    core,pose=scene();node=SimpleNamespace(rolling_planner_enabled=True,selector=core,cfg=core.cfg)
    low=LatticeRoutePlanner.inspection_config(node,pose,0.)
    pose[3]=30/3.6
    high=LatticeRoutePlanner.inspection_config(node,pose,1.)
    assert low.minimum_horizon_m==low.maximum_horizon_m==28.
    assert high.minimum_horizon_m==high.maximum_horizon_m>low.maximum_horizon_m
    assert core.cfg.minimum_horizon_m==35. and core.cfg.maximum_horizon_m==100.
    node.rolling_planner_enabled=False
    assert LatticeRoutePlanner.inspection_config(node,pose,2.) is core.cfg


def test_search_miss_retains_only_freshly_revalidated_geometry(executor):
    n=executor;n.tick();assert n.output.msg.valid
    old=n.candidate
    failure=copy.deepcopy(old);failure.valid=False;failure.blocked=True
    failure.status='BLOCKED: ROLLING_NO_EXECUTABLE_CORRIDOR'
    n.on_candidate(failure);n.tick()
    assert n.candidate is old and n.output.msg.valid and not n.output.msg.blocked
    ob=TrackedObstacle();ob.id=42;ob.pose.position=Point(x=10.);ob.pose.orientation.w=1.
    ob.size=Vector3(x=4.,y=2.,z=2.);ob.last_observed_stamp=n.objects.header.stamp
    ob.occupied_footprint=[Point(x=x,y=y) for x,y in [(8.,-1.),(12.,-1.),(12.,1.),(8.,1.)]]
    n.objects.objects=[ob];n.tick()
    assert not n.output.msg.valid and n.output.msg.blocked
