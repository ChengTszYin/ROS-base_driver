from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # ===== Arguments =====
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    resolution = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')

    # Change this path to your actual config folder
    configuration_directory = LaunchConfiguration(
        'configuration_directory',
        default=os.path.join(
            os.path.expanduser('~'),
            'ros2_ws/src/robot_cartographer/config'
        )
    )

    configuration_basename = LaunchConfiguration(
        'configuration_basename',
        default='backpack_2d.lua'
    )

    # ===== Cartographer Node =====
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename
        ],
        # Uncomment and modify if your topics have different names
        # remappings=[
        #     ('scan', '/scan'),
        #     ('odom', '/odom'),
        # ]
    )

    # ===== Occupancy Grid Node (publishes /map) =====
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-resolution', resolution,
            '-publish_period_sec', publish_period_sec
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('publish_period_sec', default_value='1.0'),
        DeclareLaunchArgument('configuration_directory',
                              default_value=os.path.join(
                                  os.path.expanduser('~'),
                                  'ros2_ws/src/robot_cartographer/config')),
        DeclareLaunchArgument('configuration_basename', default_value='backpack_2d.lua'),

        cartographer_node,
        occupancy_grid_node,
    ])