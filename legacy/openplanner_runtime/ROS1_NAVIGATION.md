# PG K-City ROS 1 navigation

The extracted `maps/pg_kcity_mgeo_extracted_v1` map matches the installed
`k-city.scene` bundle. The planner uses directed road links, not the lightweight
dashed boundary display. It reuses `mgeo_lanes/planner.py` and the Pure Pursuit
follower from `__pycache__/camera/linetrack1.py`.

Run Runtime Manager, the lightweight boundary display and the ROS 1 status bridge
first. Only one program may receive MORAI status UDP 9094. For this PG K-City map,
the status bridge uses the same local coordinate system:

```bash
bash openplanner_runtime/run_ros1_vehicle.sh --offset 0 0 0
bash openplanner_runtime/run_ros1_navigation.sh
```

Navigation opens RViz and a **MORAI Route Control - 3 km/h** window. In RViz,
select **2D Nav Goal**, click a road, and drag in the desired direction of travel.
Check the green planned path, green start point and red goal point. In the control
window, click **START** to engage; click **STOP** or press Space/Escape in that
window to brake. **CLEAR ROUTE** stops and removes the route. Goal changes also
stop the current route before replanning. Closing the control window stops motion
and hides the controls while planning stays available. Run the navigation command
again to show the controls. Closing Runtime Manager stops the navigation session.

MORAI must receive external control at `127.0.0.1:9093`, and send fresh vehicle
status to `127.0.0.1:9094`. No simulator control is sent during planning or while
idle. Initial target speed is at most 3 km/h. A valid start needs fresh status,
matching map ID and alignment with the current route. Lost status, worker failure,
position jumps, route deviation and arrival cause braking. These checks do not
provide obstacle, pedestrian, traffic-light or lane-change handling.

ROS 1 topics:

- Goal: `/morai_nav/goal` (`geometry_msgs/PoseStamped`, frame `map`)
- Planned route: `/morai_nav/path` (`nav_msgs/Path`)
- Start/goal/lookahead markers: `/morai_nav/markers`
- Status: `/morai_nav/status`
- Vehicle input: `/morai/status_json` from the single UDP status bridge

Services: `/morai_nav/start`, `/morai_nav/stop`, `/morai_nav/clear` (`std_srvs/Trigger`).
Logs: `ros1-navigation.log`, `ros1-navigation-worker.log`, `ros1-navigation-rviz.log`.
The local Python 3 worker calculates paths and commands; only the ROS 1 frontend
sends simulator control UDP. The worker itself has no vehicle-command socket.

Verification covers a kinematic closed-loop goal arrival, route validity and
timeouts, and a ROS 1 integration check using an isolated UDP sink **49155**.
Live simulator START is deliberately left to the operator after reviewing a goal.
