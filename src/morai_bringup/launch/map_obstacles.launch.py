"""3D MGeo map + ego + global obstacle boxes; no raw pointcloud displays."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share=Path(get_package_share_directory('morai_bringup'))
    lidar=Path(get_package_share_directory('morai_lidar_perception'))
    return LaunchDescription([
        DeclareLaunchArgument('start_driver',default_value='true'),
        DeclareLaunchArgument('save_path',default_value=''),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/navigation.launch.py')),
                                 launch_arguments={'camera':'false','rviz':'false','drive_enabled':'false',
                                                   'save_path':LaunchConfiguration('save_path')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(lidar/'launch/lidar.launch.py')),
                                 launch_arguments={'rviz':'false','start_driver':LaunchConfiguration('start_driver')}.items()),
        Node(package='morai_lidar_perception',executable='map_obstacle_view',
             additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'},
             parameters=[str(lidar/'config/lidar.yaml')],output='screen'),
        Node(package='rviz2',executable='rviz2',name='map_obstacle_rviz',
             arguments=['-d',str(share/'rviz/map_obstacles_3d.rviz')],output='screen'),
    ])
