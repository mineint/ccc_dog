"""
MID360s 雷达 + FAST-LIO 一键启动

启动方式：
    ros2 launch go_topic lidar_launch.py
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import os


def generate_launch_description():
    livox_pkg = get_package_share_directory('livox_ros_driver2')
    fastlio_pkg = get_package_share_directory('fast_lio')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(livox_pkg, 'launch_ROS2', 'rviz_MID360s_launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(fastlio_pkg, 'launch', 'mapping.launch.py')
            ),
            launch_arguments={'rviz': 'false'}.items()
        ),
        Node(
            package='go_topic',
            executable='lidar_node',
            name='lidar_node',
            output='screen'
        ),
    ])
