from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fullscreen', default_value='true'),
        DeclareLaunchArgument('enable_walk', default_value='true'),
        Node(
            package='g1_cheer_ui',
            executable='cheer_gui',
            name='g1_cheer_touchscreen',
            output='screen',
            parameters=[{'fullscreen': LaunchConfiguration('fullscreen'),
                         'enable_walk': LaunchConfiguration('enable_walk')}],
        ),
    ])
