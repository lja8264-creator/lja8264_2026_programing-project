from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
 params=str(Path(get_package_share_directory('autoware_simple_pure_pursuit'))/'config/simple_pure_pursuit.param.yaml')
 vehicle=str(Path(get_package_share_directory('autoware_vehicle_info_utils'))/'config/vehicle_info.param.yaml')
 return LaunchDescription([Node(package='autoware_simple_pure_pursuit',executable='autoware_simple_pure_pursuit_exe',name='simple_pure_pursuit',parameters=[params,vehicle,{'wheel_base':2.7,'lookahead_min_distance':2.0}],remappings=[('~/input/odometry','/localization/kinematic_state'),('~/input/trajectory','/planning/trajectory'),('~/output/control_command','/control/trajectory_follower/control_cmd')],output='screen')])
