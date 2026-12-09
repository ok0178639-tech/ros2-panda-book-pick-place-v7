from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_path = LaunchConfiguration('image_path')
    output_dir = LaunchConfiguration('output_dir')
    return LaunchDescription([
        DeclareLaunchArgument('image_path'),
        DeclareLaunchArgument('intrinsics_file'),
        DeclareLaunchArgument('calibration_file'),
        DeclareLaunchArgument('output_dir', default_value='/tmp/robot_task_outputs'),
        Node(
            package='robot_book_task',
            executable='file_image_publisher',
            name='file_image_publisher',
            parameters=[{
                'image_path': image_path,
                'topic': '/camera/image_raw_file',
                'frame_id': 'camera_color_optical_frame',
            }],
            output='screen',
        ),
        Node(
            package='robot_book_task',
            executable='normalize_image_frame',
            name='image_frame_normalizer',
            parameters=[{'input_topic': '/camera/image_raw_file',
                         'output_topic': '/camera/image_normalized'}],
            output='screen',
        ),
        Node(
            package='robot_book_task',
            executable='detect_target_book',
            name='target_book_detector',
            parameters=[{'image_topic': '/camera/image_normalized',
                         'intrinsics_file':LaunchConfiguration('intrinsics_file'),
                         'calibration_file':LaunchConfiguration('calibration_file'),
                         'output_dir': output_dir}],
            output='screen',
        ),
    ])
