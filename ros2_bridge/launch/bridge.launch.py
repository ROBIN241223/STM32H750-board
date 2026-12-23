#!/usr/bin/env python3
"""
Launch file for STM32 ROS2 Bridge
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for STM32 communication'
    )

    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Baud rate for serial communication'
    )
    mavlink_udp_port_arg = DeclareLaunchArgument(
        'mavlink_udp_port', default_value='14550',
        description='UDP port receiving MAVLink from QGroundControl'
    )

    enable_mavlink_arg = DeclareLaunchArgument(
        'enable_mavlink', default_value='true',
        description='Accept QGroundControl over MAVLink UDP'
    )

    bridge_node = Node(
        package='stm32_bridge',
        executable='bridge_node.py',
        name='stm32_bridge',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'mavlink_udp_port': LaunchConfiguration('mavlink_udp_port'),
            'enable_mavlink': ParameterValue(LaunchConfiguration('enable_mavlink'), value_type=bool),
        }],
        output='screen',
        remappings=[],
    )

    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        mavlink_udp_port_arg,
        enable_mavlink_arg,
        bridge_node,
    ])
