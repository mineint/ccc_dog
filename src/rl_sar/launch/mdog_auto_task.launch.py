from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    current_file = Path(__file__).resolve()
    workspace_root = current_file.parents[3]
    task_ros_dir = workspace_root / "src" / "drivers" / "task_ros"

    livox_pkg = get_package_share_directory("livox_ros_driver2")
    fastlio_pkg = get_package_share_directory("fast_lio")
    sc_pgo_pkg = get_package_share_directory("sc_pgo_ros2")

    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    task_command_topic = LaunchConfiguration("task_command_topic")
    odometry_pose_topic = LaunchConfiguration("odometry_pose_topic")
    vision_topic = LaunchConfiguration("vision_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    serial_port = LaunchConfiguration("serial_port")
    baud_rate = LaunchConfiguration("baud_rate")
    frame_id = LaunchConfiguration("frame_id")
    driver_type = LaunchConfiguration("driver_type")
    print_motor_positions = LaunchConfiguration("print_motor_positions")
    rl_real_in_terminal = LaunchConfiguration("rl_real_in_terminal")

    return LaunchDescription([
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("task_command_topic", default_value="/task_command"),
        DeclareLaunchArgument("odometry_pose_topic", default_value="/r1/odometry_pose"),
        DeclareLaunchArgument("vision_topic", default_value="/yolo_detections_basic"),
        DeclareLaunchArgument("imu_topic", default_value="/imu_data_ros"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("baud_rate", default_value="460800"),
        DeclareLaunchArgument("frame_id", default_value="basic_id"),
        DeclareLaunchArgument("driver_type", default_value="ros_serial"),
        DeclareLaunchArgument("print_motor_positions", default_value="false"),
        DeclareLaunchArgument("rl_real_in_terminal", default_value="true"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(livox_pkg) / "launch_ROS2" / "msg_MID360s_launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(fastlio_pkg) / "launch" / "mapping.launch.py")
            ),
            launch_arguments={"rviz": "false"}.items()
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(sc_pgo_pkg) / "launch" / "sc_pgo_launch.py")
            )
        ),

        ExecuteProcess(
            cmd=[
                "python3",
                str(task_ros_dir / "odometry_node.py"),
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                str(task_ros_dir / "task_node.py"),
                "--ros-args",
                "-p", ["vision_topic:=", vision_topic],
                "-p", ["task_command_topic:=", task_command_topic],
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                str(task_ros_dir / "vision_node.py"),
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                str(task_ros_dir / "lidar_node.py"),
            ],
            output="screen",
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(current_file.parent / "autoer_task_ros.launch.py")
            ),
            launch_arguments={
                "cmd_vel_topic": cmd_vel_topic,
                "task_command_topic": task_command_topic,
                "odometry_pose_topic": odometry_pose_topic,
            }.items()
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(current_file.parent / "mdog_real.launch.py")
            ),
            launch_arguments={
                "use_rc_input": "false",
                "auto_navigation_mode": "true",
                "imu_topic": imu_topic,
                "serial_port": serial_port,
                "baud_rate": baud_rate,
                "frame_id": frame_id,
                "driver_type": driver_type,
                "print_motor_positions": print_motor_positions,
                "rl_real_in_terminal": rl_real_in_terminal,
            }.items()
        ),
    ])
