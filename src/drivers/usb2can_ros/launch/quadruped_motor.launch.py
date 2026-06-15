from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="usb2can_ros",
                executable="quadruped_motor_node",
                name="quadruped_motor_node",
                output="screen",
                parameters=[
                    {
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
                        "position_signs": [
                            -1.0, -1.0, -1.0,
                            -1.0, 1.0, 1.0,
                            1.0, -1.0, -1.0,
                            1.0, 1.0, 1.0,
                        ],
                        "position_offsets": [
                            0.4857, 0.9565, -2.5144,
                            -0.4857, 0.9565, -2.5144,
                            0.4857, 0.9565, -2.5144,
                            -0.4857, 0.9565, -2.5144,
                        ],
                    }
                ],
            )
        ]
    )
