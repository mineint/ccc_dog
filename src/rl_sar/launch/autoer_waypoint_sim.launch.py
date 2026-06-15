from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="rl_sar",
            executable="autoer_cmd_vel_node",
            name="autoer_cmd_vel_node",
            output="screen",
            parameters=[{
                "current_pose_topic": "/autoer/current_pose",
                "target_pose_topic": "/autoer/target_pose",
                "cmd_vel_topic": "/cmd_vel",
                "publish_rate_hz": 50.0,
                "control_dt": 0.02,
                "use_fixed_target": False,
                "use_internal_waypoints": True,
                "auto_start_mission": True,
                "reach_xy_threshold": 0.08,
                "reach_yaw_threshold": 0.20,
                "loop_waypoints": False,
            }],
        ),
    ])
