"""
SC-PGO Node Launch File

启动ScanContext回环检测和位姿图优化节点
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
