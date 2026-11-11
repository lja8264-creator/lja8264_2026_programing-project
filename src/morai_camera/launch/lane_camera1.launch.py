"""Camera-1 UDP receiver and calibrated lane recognition, without control."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('morai_camera'))
    args = dict(start_camera='true', camera_port='9092', image_topic='/camera/image_raw',
                show_window='true', sensor_file=str(share / 'config/camera1_sensor.json'),
                bev_near_m='.8', bev_far_m='5.6', bev_width_m='6.4', ground_z='0.0')
    def value(name, kind=str):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)
    camera = Node(package='morai_camera', executable='camera_receiver',
        condition=IfCondition(LaunchConfiguration('start_camera')),
        parameters=[dict(camera_port=value('camera_port', int), frame_id='Camera-1', show_window=False)],
        remappings=[('/camera/image_raw', LaunchConfiguration('image_topic'))], output='screen')
    detector = Node(package='morai_camera', executable='lane_detector', parameters=[{
        name: value(name, kind) for name, kind in dict(show_window=bool, image_topic=str,
            sensor_file=str, bev_near_m=float, bev_far_m=float, bev_width_m=float, ground_z=float).items()
    }], output='screen')
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason=f'{name} exited'))]))
        for node, name in [(camera, 'Camera-1 receiver'), (detector, 'lane detector')]]
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in args.items()],
                              *handlers, camera, detector])
