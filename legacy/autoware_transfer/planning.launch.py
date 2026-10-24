"""Read-only planning preview. No MORAI command publisher or vehicle control."""
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
 map_dir=Path(__file__).resolve().parent/'katri_v2'
 vehicle=str(Path(get_package_share_directory('autoware_vehicle_info_utils'))/'config/vehicle_info.param.yaml')
 mission=str(Path(get_package_share_directory('autoware_mission_planner'))/'config/mission_planner.param.yaml')
 return LaunchDescription([
  Node(package='autoware_map_projection_loader',executable='autoware_map_projection_loader_node',name='map_projection_loader',parameters=[{'map_projector_info_path':str(map_dir/'map_projector_info.yaml'),'lanelet2_map_path':str(map_dir/'lanelet2_map.osm')}],remappings=[('output/map_projector_info','/map/map_projector_info')],output='screen'),
  Node(package='autoware_map_loader',executable='autoware_lanelet2_map_loader',name='lanelet2_map_loader',parameters=[{'lanelet2_map_path':str(map_dir/'lanelet2_map.osm'),'center_line_resolution':1.0,'use_waypoints':False,'allow_unsupported_version':True}],remappings=[('input/map_projector_info','/map/map_projector_info'),('output/lanelet2_map','/map/vector_map')],output='screen'),
  Node(package='autoware_mission_planner',executable='mission_planner',name='mission_planner',parameters=[mission,vehicle],remappings=[('~/input/vector_map','/map/vector_map'),('~/input/odometry','/localization/kinematic_state'),('~/input/operation_mode_state','/system/operation_mode/state'),('~/debug/route_marker','/planning/mission_planning/route_marker')],output='screen')])
