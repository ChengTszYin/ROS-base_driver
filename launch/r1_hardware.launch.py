import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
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

    # Odometry source.  false (default) integrates the wheel rpm the STM32 sends
    # back in its telemetry frame; true integrates cmd_vel instead, which is the
    # only way to get a moving pose while the drive feedback path is dead
    # (RS-485 RO -> PA3).  See the node's log for which one it is using.
    odom_from_cmd_vel_arg = DeclareLaunchArgument(
        'odom_from_cmd_vel',
        default_value='false',
        description='Integrate cmd_vel instead of wheel feedback (open-loop odometry)'
    )

    # Odometry source: auto (drive feedback if the motor bus answers, cmd_vel
    # otherwise), feedback (never invent motion) or cmd_vel (always open loop).
    odom_source_arg = DeclareLaunchArgument(
        'odom_source',
        default_value='auto',
        description='auto | feedback | cmd_vel - where the wheel speeds come from'
    )

    odom_linear_scale_arg = DeclareLaunchArgument(
        'odom_linear_scale',
        default_value='1.0',
        description='Scale factor applied to the integrated distance'
    )

    # ---------- Node ----------
    robot_interface_node = Node(
        package='robot_interface',          # <-- change to your actual package name
        executable='robot_interface_node',  # <-- must match the name in CMakeLists.txt
        name='robot_interface_node',
        # output='screen',
        parameters=[{
            'ser_port': LaunchConfiguration('ser_port'),
            'odom_source': LaunchConfiguration('odom_source'),
            'odom_from_cmd_vel': ParameterValue(
                LaunchConfiguration('odom_from_cmd_vel'), value_type=bool),
            'odom_linear_scale': ParameterValue(
                LaunchConfiguration('odom_linear_scale'), value_type=float),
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
        odom_from_cmd_vel_arg,
        odom_source_arg,
        odom_linear_scale_arg,
        robot_interface_node,
        lidar_node,
        lidar_tf_node,
    ])
