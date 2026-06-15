# Copyright (c) 2024-2025 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

import shlex
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 这些 LaunchConfiguration 主要保留给后续切换传感器/驱动话题时使用。
    imu_topic = LaunchConfiguration("imu_topic")
    imu_yaw_correction_deg = LaunchConfiguration("imu_yaw_correction_deg")
    rc_scale_x = LaunchConfiguration("rc_scale_x")
    rc_scale_y = LaunchConfiguration("rc_scale_y")
    rc_scale_yaw = LaunchConfiguration("rc_scale_yaw")
    print_corrected_imu = LaunchConfiguration("print_corrected_imu")
    print_gravity_observation = LaunchConfiguration("print_gravity_observation")
    use_rc_input = LaunchConfiguration("use_rc_input")
    auto_navigation_mode = LaunchConfiguration("auto_navigation_mode")
    attitude_protect_enabled = LaunchConfiguration("attitude_protect_enabled")
    attitude_protect_limit_deg = LaunchConfiguration("attitude_protect_limit_deg")
    rl_real_in_terminal = LaunchConfiguration("rl_real_in_terminal")
    motor_state_topic = LaunchConfiguration("motor_state_topic")
    motor_command_topic = LaunchConfiguration("motor_command_topic")
    print_motor_positions = LaunchConfiguration("print_motor_positions")
    serial_port = LaunchConfiguration("serial_port")
    baud_rate = LaunchConfiguration("baud_rate")
    frame_id = LaunchConfiguration("frame_id")
    driver_type = LaunchConfiguration("driver_type")

    # 新终端里默认不会自动带上当前 overlay 工作区环境，直接启动二进制时会缺少
    # usb2can_ros / yesense / rl_sar 的运行时库。因此这里显式 source 当前工作区。
    workspace_root = Path(__file__).resolve().parents[3]
    setup_script = workspace_root / "install" / "setup.bash"
    rl_real_terminal_prefix = (
        "gnome-terminal -- bash -lc "
        + shlex.quote(
            f"source /opt/ros/${{ROS_DISTRO:-humble}}/setup.bash && "
            f"source {shlex.quote(str(setup_script))} && "
            "\"$@\"; "
            "status=$?; "
            "echo; "
            "echo \"rl_real_mdog exited with code ${status}\"; "
            "echo \"Press Enter to close this terminal...\"; "
            "read; "
            "exit ${status}"
        )
        + " bash"
    )

    yesense_node = Node(
        package="yesense_std_ros2",
        executable="yesense_node_publisher",
        name="yesense_pub",
        output="screen",
        # YESENSE IMU 驱动节点：负责把串口数据发布成 ROS2 IMU 话题。
        parameters=[{
            "serial_port": serial_port,
            "baud_rate": baud_rate,
            "frame_id": frame_id,
            "driver_type": driver_type,
        }],
    )

    usb2can_node = Node(
        package="usb2can_ros",
        executable="quadruped_motor_node",
        name="quadruped_motor_node",
        output="screen",
        # 这里先沿用现有的 usb2can 电机驱动模板把 mdog 链路接通。
        # 如果 mdog 的编码器零位或转向不同，position_signs / position_offsets
        # 需要按实机重新标定后再直接上电跑。
        # position_signs / position_offsets 负责把驱动原始编码器方向和零位
        # 对齐到机器人约定的关节正方向与机械零位。
        # joint_reduction_ratios 使用“电机侧转角 / 关节侧转角”定义减速比。
        # mdog 当前四个小腿关节（ankle）为 1.5，其余关节保持 1.0。
        parameters=[{
            "device0_name": "USB2CAN0",
            "device1_name": "USB2CAN1",
            "use_device0": True,
            "use_device1": True,
            "control_frequency_hz": 1000.0,
            "state_publish_frequency_hz": 500.0,
            "command_timeout_ms": 100,
            "auto_enable": True,
            "allow_command_without_enable": False,
            "passive_on_timeout": True,
            "print_motor_positions": ParameterValue(print_motor_positions, value_type=bool),
            "position_signs": [
                -1.0, -1.0,  1.0,
                -1.0,  1.0, -1.0,
                 1.0, -1.0,  1.0,
                 1.0,  1.0, -1.0,
            ],
            "position_offsets": [
                0.4857, 0.9565, -2.578276,
                -0.4857, 0.9565, -2.578276,
                0.4857, 0.9565, -2.578276,
                -0.4857, 0.9565, -2.578276,
            ],
            "joint_reduction_ratios": [
                1.0, 1.0, 1.5,
                1.0, 1.0, 1.5,
                1.0, 1.0, 1.5,
                1.0, 1.0, 1.5,
            ],
        }],
    )

    rl_real_mdog_node_terminal = Node(
        package="rl_sar",
        executable="rl_real_mdog",
        name="rl_real_mdog",
        output="screen",
        prefix=rl_real_terminal_prefix,
        condition=IfCondition(rl_real_in_terminal),
        # 这里默认保留 IMU yaw 补偿入口，同时保留命令行覆盖能力。
        # 用 ParameterValue(..., value_type=float) 强制按 double 传给 C++ 节点，
        # 避免 180 这类整数字面量在 ROS2 参数系统里被识别成 integer。
        parameters=[{
            "imu_topic": imu_topic,
            "imu_yaw_correction_deg": ParameterValue(imu_yaw_correction_deg, value_type=float),
            "rc_scale_x": ParameterValue(rc_scale_x, value_type=float),
            "rc_scale_y": ParameterValue(rc_scale_y, value_type=float),
            "rc_scale_yaw": ParameterValue(rc_scale_yaw, value_type=float),
            "use_rc_input": ParameterValue(use_rc_input, value_type=bool),
            "auto_navigation_mode": ParameterValue(auto_navigation_mode, value_type=bool),
            "attitude_protect_enabled": ParameterValue(attitude_protect_enabled, value_type=bool),
            "attitude_protect_limit_deg": ParameterValue(attitude_protect_limit_deg, value_type=float),
            "print_corrected_imu": ParameterValue(print_corrected_imu, value_type=bool),
            "print_gravity_observation": ParameterValue(print_gravity_observation, value_type=bool),
            "motor_state_topic": motor_state_topic,
            "motor_command_topic": motor_command_topic,
        }],
    )

    rl_real_mdog_node_inline = Node(
        package="rl_sar",
        executable="rl_real_mdog",
        name="rl_real_mdog",
        output="screen",
        condition=UnlessCondition(rl_real_in_terminal),
        parameters=[{
            "imu_topic": imu_topic,
            "imu_yaw_correction_deg": ParameterValue(imu_yaw_correction_deg, value_type=float),
            "rc_scale_x": ParameterValue(rc_scale_x, value_type=float),
            "rc_scale_y": ParameterValue(rc_scale_y, value_type=float),
            "rc_scale_yaw": ParameterValue(rc_scale_yaw, value_type=float),
            "use_rc_input": ParameterValue(use_rc_input, value_type=bool),
            "auto_navigation_mode": ParameterValue(auto_navigation_mode, value_type=bool),
            "attitude_protect_enabled": ParameterValue(attitude_protect_enabled, value_type=bool),
            "attitude_protect_limit_deg": ParameterValue(attitude_protect_limit_deg, value_type=float),
            "print_corrected_imu": ParameterValue(print_corrected_imu, value_type=bool),
            "print_gravity_observation": ParameterValue(print_gravity_observation, value_type=bool),
            "motor_state_topic": motor_state_topic,
            "motor_command_topic": motor_command_topic,
        }],
    )

    return LaunchDescription([
        # 这些参数主要用于切换不同硬件端口、话题名，或在后续恢复动态 IMU 补偿配置时使用。
        DeclareLaunchArgument("imu_topic", default_value="/imu_data_ros"),
        DeclareLaunchArgument("imu_yaw_correction_deg", default_value="0"),
        DeclareLaunchArgument("rc_scale_x", default_value="1.0"),
        DeclareLaunchArgument("rc_scale_y", default_value="1.0"),
        DeclareLaunchArgument("rc_scale_yaw", default_value="1.0"),
        DeclareLaunchArgument("use_rc_input", default_value="true"),
        DeclareLaunchArgument("auto_navigation_mode", default_value="false"),
        DeclareLaunchArgument("attitude_protect_enabled", default_value="true"),
        DeclareLaunchArgument("attitude_protect_limit_deg", default_value="75.0"),
        DeclareLaunchArgument("print_corrected_imu", default_value="false"),
        DeclareLaunchArgument("print_gravity_observation", default_value="true"),
        DeclareLaunchArgument("rl_real_in_terminal", default_value="true"),
        DeclareLaunchArgument("motor_state_topic", default_value="/motor_state"),
        DeclareLaunchArgument("motor_command_topic", default_value="/motor_command"),
        DeclareLaunchArgument("print_motor_positions", default_value="false"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("baud_rate", default_value="460800"),
        DeclareLaunchArgument("frame_id", default_value="basic_id"),
        DeclareLaunchArgument("driver_type", default_value="ros_serial"),
        yesense_node,
        usb2can_node,
        rl_real_mdog_node_terminal,
        rl_real_mdog_node_inline,
    ])
