from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input_dir'),
        Node(
            package='robot_book_task',
            executable='validate_inputs',
            parameters=[{'input_dir': LaunchConfiguration('input_dir')}],
            output='screen',
        ),
    ])
