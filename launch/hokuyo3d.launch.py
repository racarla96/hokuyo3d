from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ip', default_value='192.168.0.10'),
        DeclareLaunchArgument('frame_id', default_value='hokuyo3d'),
        Node(package='hokuyo3d', executable='hokuyo3d_node', name='hokuyo3d', output='screen',
             parameters=[{'ip': LaunchConfiguration('ip'),
                          'frame_id': LaunchConfiguration('frame_id')}]),
    ])
