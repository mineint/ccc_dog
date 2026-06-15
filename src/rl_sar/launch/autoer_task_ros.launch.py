from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("task_command_topic", default_value="/task_command"),
        DeclareLaunchArgument("odometry_pose_topic", default_value="/r1/odometry_pose"),
        DeclareLaunchArgument("publish_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("control_dt", default_value="0.02"),
        DeclareLaunchArgument("task_coordinate_scale", default_value="1.0"),
        DeclareLaunchArgument("stop_cmd_during_grab", default_value="true"),
        Node(
            package="rl_sar",
            executable="autoer_cmd_vel_node",
            name="autoer_cmd_vel_node",
            output="screen",
            parameters=[{
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                "publish_rate_hz": ParameterValue(LaunchConfiguration("publish_rate_hz"), value_type=float),
                "control_dt": ParameterValue(LaunchConfiguration("control_dt"), value_type=float),
                "use_task_command_mode": True,
                "use_internal_waypoints": False,
                "use_fixed_target": False,
                "task_command_topic": LaunchConfiguration("task_command_topic"),
                "odometry_pose_topic": LaunchConfiguration("odometry_pose_topic"),
                "task_coordinate_scale": ParameterValue(LaunchConfiguration("task_coordinate_scale"), value_type=float),
                "stop_cmd_during_grab": ParameterValue(LaunchConfiguration("stop_cmd_during_grab"), value_type=bool),
            }],
        ),
    ])
