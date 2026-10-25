"""MGeo navigation + optional independent camera processing; preview by default."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def start(context):
    def value(name):return context.launch_configurations[name]
    def boolean(name):return value(name).lower() in ('true','1','yes')
    nav=Path(get_package_share_directory('morai_navigation'))
    config=Path(get_package_share_directory('morai_bringup'))/'config/vehicle.yaml'
    map_path=value('map_path') or str(nav/'maps/katri')
    frame='mgeo_local'
    speed=float(value('max_speed_kmh'));drive=boolean('drive_enabled')
    common={'frame_id':frame,'max_speed_kmh':speed,'drive_enabled':drive}
    nodes=[
        Node(package='morai_vehicle_interface',executable='vehicle_state_publisher',
             parameters=[str(config),{'frame_id':frame,'status_port':int(value('status_port'))}],output='screen'),
        Node(package='morai_vehicle_interface',executable='vehicle_state_subscriber',output='screen'),
        Node(package='morai_vehicle_interface',executable='vehicle_command_bridge',
             parameters=[str(config),common,{'command_port':int(value('command_port'))}],output='screen'),
        Node(package='morai_navigation',executable='map_publisher',
             parameters=[{'map_path':map_path,'frame_id':frame}],output='screen'),
        Node(package='morai_navigation',executable='global_planner',
             parameters=[{'map_path':map_path,'frame_id':frame,'append_goals':boolean('append_goals'),'allow_lane_changes':boolean('allow_lane_changes'),
                          'save_path':value('save_path') or str(Path.home()/'.ros/morai_navigation/last_plan.json')}],output='screen'),
        Node(package='morai_navigation',executable='path_tracker',
             parameters=[str(config),common,{'auto_start':boolean('auto_start'),'corner_speed_kmh':min(speed,float(value('corner_speed_kmh')))}],output='screen'),
        Node(package='morai_navigation',executable='route_rviz',
             parameters=[{'frame_id':frame,'recorded_route':value('recorded_route')}],output='screen'),
    ]
    if boolean('camera'):
        nodes += [Node(package='morai_camera',executable='camera_receiver',
                       parameters=[{'camera_port':int(value('camera_port'))}],output='screen'),
                  Node(package='morai_camera',executable='lane_detector',
                       parameters=[{'show_window':boolean('lane_window')}],output='screen')]
    if boolean('rviz'):
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(nav/'rviz/navigation.rviz')],output='screen'))
    return nodes


def generate_launch_description():
    defaults={'drive_enabled':'false','auto_start':'false','max_speed_kmh':'3.0','corner_speed_kmh':'3.0',
              'rviz':'true','camera':'true','lane_window':'false',
              'allow_lane_changes':'true','append_goals':'false','map_path':'','status_port':'9094','camera_port':'9092','command_port':'9093','recorded_route':'','save_path':''}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])
