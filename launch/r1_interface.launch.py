import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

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
        description='Serial port of the YDLidar'
    )

    lidar_params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            get_package_share_directory('ydlidar_ros2_driver'),
            'params',
            'ydlidar_x3.yaml'
        ),
        description='Path to YDLidar parameters file'
    )
    

    # ---------- Node ----------
    robot_interface_node = Node(
        package='robot_interface',          # <-- change to your actual package name
        executable='robot_interface_node',  # <-- must match the name in CMakeLists.txt
        name='robot_interface_node',
        output='screen',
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
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('params_file'),   # load the YAML first
            {
                'port': LaunchConfiguration('lidar_port')  # override only the port
            }
        ],
    )

    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_laser',
        arguments=['0', '0', '0.02', '0', '0', '0', 'base_link', 'laser'],
    )

    return LaunchDescription([
        driver_port_arg,
        lidar_port_arg,
        lidar_params_file_arg,
        robot_interface_node,
        lidar_node,
        lidar_tf_node,
    ])