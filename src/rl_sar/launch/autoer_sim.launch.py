from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("current_pose_topic", default_value="/autoer/current_pose"),
        DeclareLaunchArgument("target_pose_topic", default_value="/autoer/target_pose"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("publish_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("use_fixed_target", default_value="true"),
        DeclareLaunchArgument("fixed_target_x", default_value="1.0"),
        DeclareLaunchArgument("fixed_target_y", default_value="0.0"),
        DeclareLaunchArgument("fixed_target_yaw", default_value="0.0"),
        Node(
            package="rl_sar",
            executable="autoer_cmd_vel_node",
            name="autoer_cmd_vel_node",
            output="screen",
            parameters=[{
                "current_pose_topic": LaunchConfiguration("current_pose_topic"),
                "target_pose_topic": LaunchConfiguration("target_pose_topic"),
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                "publish_rate_hz": ParameterValue(LaunchConfiguration("publish_rate_hz"), value_type=float),
                "control_dt": 0.02,
                "use_fixed_target": ParameterValue(LaunchConfiguration("use_fixed_target"), value_type=bool),
                "fixed_target_x": ParameterValue(LaunchConfiguration("fixed_target_x"), value_type=float),
                "fixed_target_y": ParameterValue(LaunchConfiguration("fixed_target_y"), value_type=float),
                "fixed_target_yaw": ParameterValue(LaunchConfiguration("fixed_target_yaw"), value_type=float),
            }],
        ),
    ])
