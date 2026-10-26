"""MGeo navigation + optional independent camera processing; preview by default."""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch_ros.actions import Node


def start(context):
    def value(name):return context.launch_configurations[name]
    def boolean(name):return value(name).lower() in ('true','1','yes')
    nav=Path(get_package_share_directory('morai_navigation'))
    config=Path(get_package_share_directory('morai_bringup'))/'config/vehicle.yaml'
    vehicle_geometry=yaml.safe_load(config.read_text())['path_tracker']['ros__parameters']
    geometry={k:float(vehicle_geometry[k]) for k in ('wheelbase','max_steer_deg','steering_command_limit','front','rear','half_width')}
    map_path=value('map_path') or str(nav/'maps/katri')
    frame='mgeo_local'
    # The user's fixed-speed profile is 30km/h, including old commands that
    # still pass max_speed_kmh:=3.0. Variable-speed experiments opt out explicitly.
    speed=30. if boolean('fixed_speed') else float(value('max_speed_kmh'));drive=boolean('drive_enabled')
    inspection=boolean('inspection_only')
    if inspection and (drive or boolean('auto_start')):
        raise ValueError('Stage 1 is manual inspection only: drive_enabled and auto_start must be false')
    common={'frame_id':frame,'max_speed_kmh':speed,'drive_enabled':drive}
    nodes=[LogInfo(msg='Stage 1: MANUAL DRIVING; no tracker or UDP command bridge' if inspection else f'Effective driving profile: {speed:.1f}km/h, fixed_speed={boolean("fixed_speed")}, drive_enabled={drive}'),
        Node(package='morai_vehicle_interface',executable='vehicle_state_publisher',
             parameters=[str(config),{'frame_id':frame,'status_port':int(value('status_port'))}],output='screen'),
        Node(package='morai_vehicle_interface',executable='vehicle_state_subscriber',output='screen'),
        Node(package='morai_navigation',executable='map_publisher',
             parameters=[{'map_path':map_path,'frame_id':frame}],output='screen'),
    ]
    if not inspection:
        nodes += [Node(package='morai_navigation',executable='global_planner',
             parameters=[{'map_path':map_path,'frame_id':frame,'append_goals':boolean('append_goals'),'allow_lane_changes':boolean('allow_lane_changes'),
                          'save_path':value('save_path') or str(Path.home()/'.ros/morai_navigation/last_plan.json')}],output='screen'),
        Node(package='morai_vehicle_interface',executable='vehicle_command_bridge',
             parameters=[str(config),common,geometry,{'command_port':int(value('command_port')),'safety_enabled':boolean('lattice_enabled')}],output='screen'),
        Node(package='morai_navigation',executable='path_tracker',
             parameters=[str(config),common,geometry,{'safety_enabled':boolean('lattice_enabled'),'fixed_speed':boolean('fixed_speed'),'lattice_enabled':boolean('lattice_enabled'),'auto_start':boolean('auto_start'),'corner_speed_kmh':min(speed,float(value('corner_speed_kmh')))}],output='screen'),
        Node(package='morai_navigation',executable='route_rviz',
             parameters=[{'frame_id':frame,'recorded_route':value('recorded_route')}],output='screen'),
        ]
    if inspection:
        nodes.append(Node(package='morai_navigation',executable='lattice_inspector',
            additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'},
            parameters=[str(config.with_name('lattice_stage1.yaml')),geometry,
                {'map_path':map_path,'frame_id':frame,'candidate_count':int(value('candidate_count')),
                 'candidate_spacing_m':float(value('candidate_spacing_m')),
                 'minimum_horizon_m':float(value('minimum_horizon_m')),
                 'maximum_horizon_m':float(value('maximum_horizon_m')),
                 'horizon_time_s':float(value('horizon_time_s'))}],output='screen'))
    elif boolean('lattice_enabled'):
        nodes.append(Node(package='morai_navigation',executable='lattice_planner',
                          additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'},
                          parameters=[geometry,{'require_tracked_obstacles':True,'map_path':map_path,'frame_id':frame,'max_speed_kmh':speed,'fixed_speed':boolean('fixed_speed'),'lane_behavior_enabled':boolean('lane_behavior_enabled'),'lane_change_min_gain_s':float(value('lane_change_min_gain_s')),'lane_change_cost_s':float(value('lane_change_cost_s')),'return_to_global_enabled':boolean('return_to_global_enabled'),'return_to_global_clear_s':float(value('return_to_global_clear_s')),'allow_lane_changes':boolean('allow_lane_changes')}],output='screen'))
    if boolean('camera'):
        nodes += [Node(package='morai_camera',executable='camera_receiver',
                       parameters=[{'camera_port':int(value('camera_port'))}],output='screen'),
                  Node(package='morai_camera',executable='lane_detector',
                       parameters=[{'show_window':boolean('lane_window')}],output='screen')]
    if boolean('rviz'):
        rviz=Path(get_package_share_directory('morai_bringup'))/'rviz/map_obstacles_3d.rviz' if inspection else nav/'rviz/navigation.rviz'
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(rviz)],output='screen'))
    return nodes


def generate_launch_description():
    defaults={'return_to_global_enabled':'true','return_to_global_clear_s':'0.0','lane_behavior_enabled':'true','lane_change_min_gain_s':'2.0','lane_change_cost_s':'2.0','fixed_speed':'false','lattice_enabled':'false','drive_enabled':'false','auto_start':'false','max_speed_kmh':'30.0','corner_speed_kmh':'30.0',
              'rviz':'true','camera':'true','lane_window':'false',
              'allow_lane_changes':'true','append_goals':'false','map_path':'','status_port':'9094','camera_port':'9092','command_port':'9093','recorded_route':'','save_path':'',
              'inspection_only':'false','candidate_count':'7','candidate_spacing_m':'1.3','minimum_horizon_m':'35.0','maximum_horizon_m':'35.0','horizon_time_s':'3.0'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])
