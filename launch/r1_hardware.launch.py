import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # ---------- Launch arguments ----------
    driver_port_arg = DeclareLaunchArgument(
        'ser_port',
        default_value='/dev/ttyUSB0',
        description='Serial port of the robot'
    )
    
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value='/dev/ttyUSB1',
        description='Serial port of the Rplidar'
    )
    
    lidar_inverted = DeclareLaunchArgument(
        'inverted',
        default_value='false',
        description='Invert the laser scan'
    )

    # ---------- Node ----------
    robot_interface_node = Node(
        package='robot_interface',          # <-- change to your actual package name
        executable='robot_interface_node',  # <-- must match the name in CMakeLists.txt
        name='robot_interface_node',
        # output='screen',
        parameters=[{
            'ser_port': LaunchConfiguration('ser_port'),
        }],
        # Optional: remappings if you want different topic names
        # remappings=[
        #     ('cmd_vel', 'your_cmd_vel'),
        #     ('odom', 'your_odom'),
        # ]
    )

    lidar_node = Node(
        package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[{'channel_type':'serial',
                         'serial_port': LaunchConfiguration('lidar_port'), 
                         'serial_baudrate': 460800, 
                         'frame_id': 'laser',
                         'inverted': LaunchConfiguration('inverted'), 
                         'angle_compensate': True, 
                         'scan_mode': 'Standard',
                         }],
    )

    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_laser',
        arguments=['0', '0', '0.02', '3.14159', '0', '0', 'base_link', 'laser'],
    )

    return LaunchDescription([
        driver_port_arg,
        lidar_port_arg,
        lidar_inverted,
        robot_interface_node,
        lidar_node,
        lidar_tf_node,
    ])
