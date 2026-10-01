#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    robot_hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('robot_interface'), 'launch', 'r1_hardware.launch.py')
        )
    )

    map_yaml_arg = DeclareLaunchArgument(
        'map',
        # default_value='/home/dllm/ros2_ws/maps/map02/map02.yaml',
        default_value='',
        description='Full path to the map yaml file'
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': LaunchConfiguration('map'),
            'use_sim_time': False,
            'topic_name': 'map',
            'frame_id': 'map',
        }]
    )

    map_locate = Node(
        package='map_locator',
        executable='realtime_memory_node',
        name='realtime_memory_node',
        output='screen'
    )

    map_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )

    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('jie_ware'),
                'launch',
                'jie_ware.launch.py'
            )
        )
    )

    rosbridge = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('rosbridge_server'),
                'launch',
                'rosbridge_websocket_launch.xml',
            ])
        ]),
        launch_arguments={
            'port': '9091',
        }.items(),
    )

    return LaunchDescription([
        robot_hardware,
        map_yaml_arg,
        map_server_node,
        map_locate,
        map_tf_node,
        robot_launch,
        rosbridge
    ])