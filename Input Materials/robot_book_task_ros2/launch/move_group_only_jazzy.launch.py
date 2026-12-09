from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # The Gazebo scene owns robot_state_publisher and ros2_control.  This
    # launch file intentionally starts only MoveIt's planning action server,
    # avoiding the official demo's second fake controller manager.
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .planning_scene_monitor(
            # Gazebo's ros2_control resource manager owns /robot_description.
            # MoveIt receives its private parameter copy from this config and
            # must not overwrite the controller-ready description with the
            # mock_components demo hardware plugin.
            publish_robot_description=False,
            publish_robot_description_semantic=False,
        )
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    ompl = moveit_config.planning_pipelines['ompl']
    ompl.setdefault('panda_arm', {})['longest_valid_segment_fraction'] = 0.001
    ompl['maximum_waypoint_distance'] = 0.005
    ompl['totg'] = {'path_tolerance': 0.001, 'resample_dt': 0.01, 'min_angle_change': 0.001}
    return LaunchDescription([
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
            arguments=["--ros-args", "--log-level", "info"],
        ),
    ])
