#!/usr/bin/env python3
"""AMCL localization: map_server + amcl + lifecycle_manager.

  ros2 launch robot_cartographer localization.launch.py \
    map:=/home/dllm/ros2_ws/maps/map03/map03.yaml

Do not run Cartographer mapping at the same time.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_interface")
    default_params = os.path.join(pkg_share, "config", "amcl.yaml")
    default_map = "/home/dllm/ros2_ws/maps/map02/map02.yaml"

    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="Full path to map yaml (map03.yaml, not .pbstream)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="AMCL parameter yaml",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
            ),

            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"yaml_filename": map_yaml},
                ],
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[
                    params_file,
                    {"use_sim_time": use_sim_time},
                ],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": ["map_server", "amcl"]},
                ],
            ),
        ]
    )