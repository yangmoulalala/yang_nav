"""Standalone launch for chassis_comm v2 (STM32H723 USB-CDC 0xA3/0xA4 pure relay)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware_config',
            default_value='config/hardware.yaml',
            description='Path to hardware.yaml (source of transport, serial_port, serial_baud, rx_timeout_s, encoder_yaw_sign)',
        ),
        DeclareLaunchArgument(
            'transport',
            default_value='',
            description='Override chassis.transport: sim | pty | serial_cdc (empty uses hardware_config)',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='',
            description='Override chassis.serial_port (empty uses hardware_config, default /dev/pnav_mcu)',
        ),
        Node(
            package='chassis_comm',
            executable='chassis_comm_node',
            name='chassis_comm',
            output='screen',
            parameters=[{
                'hardware_config': LaunchConfiguration('hardware_config'),
                'transport': LaunchConfiguration('transport'),
                'serial_port': LaunchConfiguration('serial_port'),
                'use_sim_time': False,
            }],
        ),
    ])
