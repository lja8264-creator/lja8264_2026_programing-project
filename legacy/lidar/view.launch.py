from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    calibration = str(Path(get_package_share_directory('velodyne_pointcloud'))/'params'/'VLP16db.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='velodyne_driver', executable='velodyne_driver_node',
             name='velodyne_driver_node', output='screen', parameters=[{
                 'device_ip':'127.0.0.1', 'port':2368, 'model':'VLP16',
                 'rpm':600.0, 'frame_id':'velodyne', 'gps_time':False}]),
        Node(package='velodyne_pointcloud', executable='velodyne_transform_node',
             name='velodyne_transform_node', output='screen', parameters=[{
                 'calibration':calibration, 'model':'VLP16', 'min_range':0.9,
                 'max_range':100.0, 'fixed_frame':'', 'target_frame':'',
                 'organize_cloud':True}]),
        Node(package='rviz2', executable='rviz2', name='lidar_rviz',
             arguments=['-d',str(Path(__file__).with_name('lidar.rviz'))],
             condition=IfCondition(LaunchConfiguration('rviz')))
    ])
