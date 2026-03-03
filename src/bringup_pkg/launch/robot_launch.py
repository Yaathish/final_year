#!/usr/bin/env python3
"""
robot_launch.py
---------------
Main bringup launch file for the 4-wheel skid steer robot.

Launched nodes:
  1. rplidar_ros   – RPLidar A1 (always)
  2. teleop_node   – Keyboard teleop (always)
  3. obstacle_node – Sector-based obstacle avoidance (always)
  4. motor_node    – Motor controller (always)
  5. encoder_node  – Wheel encoder reader (always)
  6. pid_node      – Per-wheel PID controller (only if use_pid=True)

Launch argument:
  use_pid  (default: 'true')  – enable/disable PID loop

Usage:
  ros2 launch bringup_pkg robot_launch.py
  ros2 launch bringup_pkg robot_launch.py use_pid:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Launch arguments ─────────────────────────────────────────────────────
    use_pid_arg = DeclareLaunchArgument(
        'use_pid',
        default_value='true',
        description='Enable PID controller and encoder feedback loop')

    use_pid = LaunchConfiguration('use_pid')

    # ── RPLidar A1 node ───────────────────────────────────────────────────────
    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'serial_port':      '/dev/ttyUSB0',
            'serial_baudrate':  115200,
            'frame_id':         'laser',
            'inverted':         False,
            'angle_compensate': True,
        }]
    )

    # ── Teleop keyboard node ─────────────────────────────────────────────────
    teleop_node = Node(
        package='teleop_pkg',
        executable='teleop_keyboard',
        name='teleop_keyboard',
        output='screen',
        prefix='xterm -e',   # open in separate terminal so stdin works
    )

    # ── Obstacle avoidance node ──────────────────────────────────────────────
    obstacle_node = Node(
        package='obstacle_pkg',
        executable='obstacle_avoid',
        name='obstacle_avoid',
        output='screen',
        parameters=[{
            'use_pid':      use_pid,
            'front_thresh': 0.50,
            'side_thresh':  0.35,
            'angular_gain': 1.5,
        }]
    )

    # ── Motor controller node ────────────────────────────────────────────────
    motor_node = Node(
        package='motor_pkg',
        executable='motor_controller',
        name='motor_controller',
        output='screen',
        parameters=[{
            'use_pid':     use_pid,
            'serial_port': '/dev/ttyUSB1',
            'baud_rate':   115200,
            'max_speed':   0.5,
            'track_width': 0.165,
        }]
    )

    # ── Encoder node ─────────────────────────────────────────────────────────
    encoder_node = Node(
        package='encoder_pkg',
        executable='encoder_node',
        name='encoder_node',
        output='screen',
        parameters=[{
            'wheel_diameter': 0.064,
            'ppr':            20,
            'publish_period': 0.03,
            'gpio_pins':      [16, 23, 24, 25],
        }]
    )

    # ── PID controller node (conditional on use_pid) ──────────────────────────
    pid_node = Node(
        package='pid_pkg',
        executable='pid_controller',
        name='pid_controller',
        output='screen',
        condition=IfCondition(use_pid),
        parameters=[{
            'kp':        1.2,
            'ki':        0.05,
            'kd':        0.01,
            'max_speed': 0.5,
        }]
    )

    return LaunchDescription([
        use_pid_arg,
        rplidar_node,
        teleop_node,
        obstacle_node,
        motor_node,
        encoder_node,
        pid_node,
    ])
