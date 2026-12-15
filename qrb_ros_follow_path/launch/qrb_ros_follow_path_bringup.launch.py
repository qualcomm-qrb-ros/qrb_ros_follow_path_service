# Copyright (c) 2026 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic',
        default_value='scan_filtered',
        description='LaserScan input topic'
    )

    path_arg = DeclareLaunchArgument(
        'path',
        default_value='',
        description='Directory to store virtual path files (e.g. /tmp/navigation). '
                    'Empty uses the built-in default path'
    )

    qti_navigation_node = Node(
        package='qrb_ros_follow_path',
        executable='qrb_ros_follow_path',
        output='screen',
        emulate_tty=True,
        parameters=[{'path': LaunchConfiguration('path')}],
        remappings=[
            ('scan', LaunchConfiguration('scan_topic')),
        ],
    )

    return LaunchDescription([
        scan_topic_arg,
        path_arg,
        qti_navigation_node
    ])

