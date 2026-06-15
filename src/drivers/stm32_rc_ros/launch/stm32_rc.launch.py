from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enable_rc_receive = LaunchConfiguration("enable_rc_receive")
    return LaunchDescription([
        DeclareLaunchArgument("enable_rc_receive", default_value="true"),
        Node(
            package="stm32_rc_ros",
            executable="stm32_rc_node",
            name="stm32_rc_node",
            output="screen",
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare("stm32_rc_ros"), "config", "stm32_rc.yaml"]
                ),
                {
                    "enable_rc_receive": ParameterValue(enable_rc_receive, value_type=bool),
                },
            ],
        ),
    ])
