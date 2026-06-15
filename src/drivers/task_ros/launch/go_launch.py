"""
MID360s 雷达 + FAST-LIO + SC-PGO 回环检测 + 控制节点 一键启动

启动方式：
    ros2 launch go_topic go_launch.py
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
                os.path.join(livox_pkg, 'launch_ROS2', 'msg_MID360s_launch.py')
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
            executable='odometry_node',
            name='odometry_node',
            output='screen',
            parameters=[{
                # 雷达外参（毫米波雷达相对于机器人中心的位置，单位：米）
                'lidar_x_offset': 0.266,
                'lidar_y_offset': 0.0,
                'lidar_z_offset': -0.0131,
            }]
        ),
        Node(
            package='go_topic',
            executable='task_node',
            name='task_node',
            output='screen'
        ),
        Node(
            package='go_topic',
            executable='vision_node',
            name='vision_node',
            output='screen',
            parameters=[{
                # 相机外参（相对于机器人中心）
                # 'camera_x': 0.0,     # 前后偏移 (米)
                # 'camera_y': 0.0,     # 左右偏移 (米)
                # 'camera_z': 0.0,     # 上下偏移 (米)
                # 'camera_roll': 0.0,  # 翻滚角 (弧度)
                # 'camera_pitch': 0.0, # 俯仰角 (弧度)
                # 'camera_yaw': 0.0,   # 偏航角 (弧度)
            }]
        ),
        Node(
            package='sc_pgo_ros2',
            executable='sc_pgo_node',
            name='sc_pgo_node',
            output='screen',
            parameters=[{
                'keyframe_meter_gap': 1.0,
                'keyframe_deg_gap': 10.0,
                'sc_dist_thres': 0.2,
                'sc_maximum_radius': 80.0,
                'icp_threshold': 0.3,
                'loop_noise': 0.01,
                'odom_noise': 0.01,
            }]
        ),
    ])
