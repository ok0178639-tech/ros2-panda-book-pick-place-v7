from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, SetEnvironmentVariable, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from pathlib import Path
import subprocess
import re
import os
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_prefix


RUNTIME_DIR = Path(os.environ.get('ROBOT_BOOK_RUNTIME_DIR', '/tmp/robot_book_runtime'))
RUNTIME_DIR.mkdir(parents=True, exist_ok=True)
GENERATED_SDF = RUNTIME_DIR / 'panda.sdf'
GENERATED_URDF = RUNTIME_DIR / 'panda.urdf'
COMBINED_SCENE = RUNTIME_DIR / 'world.sdf'
PLUGIN_ALIAS_DIR = RUNTIME_DIR / 'plugins'
PLUGIN_ALIAS = PLUGIN_ALIAS_DIR / 'librobot_attachment_system.so'
GENERATED_BRIDGE = RUNTIME_DIR / 'evidence_bridge.yaml'
GZ_CLI = '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'
GZ_VENDOR_LIBS = ':'.join(str(path) for path in Path('/opt/ros/jazzy/opt').glob('*_vendor/lib'))


def _prepare_robot_sdf(context, *args, **kwargs):
    """Convert the controller-ready Panda URDF to a real SDF model first.

    The conversion happens before Gazebo starts so the controller-ready Panda
    model is preloaded in the same world as the persistent book entity.
    """
    urdf_path = Path(context.perform_substitution(LaunchConfiguration('robot_urdf')))
    config_path = Path(context.perform_substitution(
        PathJoinSubstitution([FindPackageShare('robot_book_task'), 'config', 'controllers_jazzy.yaml'])))
    urdf_source = urdf_path.read_text(encoding='utf-8').replace(
        '__ROBOT_BOOK_CONTROLLER_CONFIG__', str(config_path)).replace(
        '/tmp/robot_task_inputs_jazzy/robot_description', str(urdf_path.parent))
    if urdf_path.suffix == '.xacro':
        source_xacro = GENERATED_URDF.with_suffix('.xacro')
        source_xacro.write_text(urdf_source, encoding='utf-8')
        expanded = subprocess.run(
            ['xacro', str(source_xacro)], check=True, text=True, capture_output=True)
        urdf = expanded.stdout
    else:
        urdf = urdf_source
    # Both physical fingers have measured/held position interfaces. The MoveIt
    # mimic model is equivalent because both fingers hold the same opening.
    urdf = urdf.replace('<mimic joint="panda_finger_joint1"/>', '')
    GENERATED_URDF.write_text(urdf, encoding='utf-8')
    package_share = Path(context.perform_substitution(FindPackageShare('robot_book_task')))
    install_lib = package_share.parent.parent / 'lib'
    workspace_install_lib = package_share.parents[3] / 'install' / 'lib'
    candidates = [install_lib, workspace_install_lib]
    source_plugin = next(
        (candidate / 'librobot_attachment_system.so'
         for candidate in candidates
         if (candidate / 'librobot_attachment_system.so').exists()),
        install_lib / 'librobot_attachment_system.so')
    if not source_plugin.exists():
        raise RuntimeError(f'Missing attachment plugin: {source_plugin}')
    if PLUGIN_ALIAS_DIR.is_symlink():
        PLUGIN_ALIAS_DIR.unlink()
    PLUGIN_ALIAS_DIR.mkdir(parents=True, exist_ok=True)
    if PLUGIN_ALIAS.is_symlink() or PLUGIN_ALIAS.exists():
        PLUGIN_ALIAS.unlink()
    PLUGIN_ALIAS.symlink_to(source_plugin)
    prebuilt_panda_sdf = package_share / 'models' / 'model_jazzy.sdf'
    if not prebuilt_panda_sdf.exists():
        raise RuntimeError(f'Missing prebuilt Jazzy Panda SDF: {prebuilt_panda_sdf}')
    panda_sdf = prebuilt_panda_sdf.read_text(encoding='utf-8')
    # ros2_control exclusively owns arm actuation.
    panda_sdf = re.sub(r"\s*<plugin\s+filename=['\"]gz-sim-joint-position-controller-system['\"].*?</plugin>", '', panda_sdf, flags=re.S)
    # Remove the obsolete oversized contact pad; retain the real hand meshes.
    panda_sdf = re.sub(r"<collision name='panda_link7_fixed_joint_lump__book_contact_pad_collision_1'>.*?</collision>", '', panda_sdf, flags=re.S)
    # The FollowJointTrajectory action drives the gz_ros2_control interfaces.
    panda_sdf = panda_sdf.replace(
        '<parameters>/mnt/e/CodexProjects/400/ros2_panda_simulation_integration_test_3_DATA_SUBMISSION_READY_V3/Input Materials/install/share/robot_book_task/config/controllers_jazzy.yaml</parameters>',
        f'<parameters>{config_path}</parameters>')
    tree = ET.fromstring(panda_sdf)
    bridge = yaml.safe_load((package_share / 'config' / 'attachment_bridge.yaml').read_text())
    inventory = []
    for link in tree.find('model').findall('link'):
        collisions = link.findall('collision')
        if not collisions:
            continue
        name = link.get('name')
        topic = '/robot_contacts/' + name
        sensor = ET.SubElement(link, 'sensor', name='audit_' + name, type='contact')
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '50'
        ET.SubElement(sensor, 'topic').text = topic
        contact = ET.SubElement(sensor, 'contact')
        for col in collisions:
            ET.SubElement(contact, 'collision').text = col.get('name')
        inventory.append({'link':name, 'topic':topic, 'collisions':[c.get('name') for c in collisions]})
        bridge.append({'ros_topic_name':topic, 'gz_topic_name':topic, 'ros_type_name':'ros_gz_interfaces/msg/Contacts', 'gz_type_name':'gz.msgs.Contacts', 'direction':'GZ_TO_ROS'})
    panda_sdf = ET.tostring(tree, encoding='unicode')
    GENERATED_BRIDGE.write_text(yaml.safe_dump(bridge))
    (RUNTIME_DIR / 'contact_inventory.yaml').write_text(yaml.safe_dump(inventory))
    GENERATED_SDF.write_text(panda_sdf, encoding='utf-8')
    scene_path = Path(context.perform_substitution(LaunchConfiguration('scene')))
    scene = scene_path.read_text(encoding='utf-8')
    model_start = panda_sdf.index('<model')
    model_end = panda_sdf.rindex('</model>') + len('</model>')
    panda_model = panda_sdf[model_start:model_end]
    panda_model = panda_model.replace('</model>', '''
    <joint name="world_fixed_base" type="fixed">
      <parent>world</parent><child>panda_link0</child>
    </joint>
    </model>''', 1)
    # The public bookshelf occupies x >= 0.025 m. Keep the Panda base outside
    # that collision volume in the initial state while retaining reachability.
    panda_model = re.sub(
        r'(<model\b[^>]*>)\s*(?:<pose>.*?</pose>\s*)?',
        r'\1\n    <pose>0.3 -0.85 0.25 0 0 0</pose>\n',
        panda_model,
        count=1,
        flags=re.S,
    )
    if '<model name="panda"' in scene or "<model name='panda'" in scene:
        raise RuntimeError('The public scene must not already contain a panda model')
    if '</world>' not in scene:
        raise RuntimeError('The public scene has no world closing element')
    book_match = re.search(r'(<model\s+name=["\']book_017["\'].*?</model>)', scene, re.S)
    if not book_match:
        raise RuntimeError('The public scene has no book_017 model')
    # AttachmentSystem creates a native DetachableJoint component on demand.
    fixture_match = re.search(r'(<model\s+name=["\']book_pickup_fixture["\'].*?</model>)', scene, re.S)
    if not fixture_match:
        raise RuntimeError('The public scene has no book_pickup_fixture model')
    # A normal static support remains collision-enabled throughout the run.
    combined = scene.replace(
        '</world>',
        f'''  {panda_model}
  <plugin filename="{PLUGIN_ALIAS}"
          name="robot_attachment_system::AttachmentSystem"/>
  <plugin filename="{PLUGIN_ALIAS}"
          name="robot_attachment_system::PhysicsContactAudit"/>
</world>''', 1)
    COMBINED_SCENE.write_text(combined, encoding='utf-8')
    return []

def _robot_state_publisher(context, *args, **kwargs):
    description = GENERATED_URDF.read_text(encoding='utf-8')
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': description,
                     'use_sim_time': True,
                     'publish_robot_description': True}],
        output='screen',
    )]

def generate_launch_description():
    scene = LaunchConfiguration('scene')
    robot_urdf = LaunchConfiguration('robot_urdf')
    robot_resource_path = LaunchConfiguration('robot_resource_path')
    output_dir = LaunchConfiguration('output_dir')
    # Quote the path because the benchmark intentionally stores the workspace under
    # a Windows-mounted directory whose path contains spaces.
    return LaunchDescription([
        DeclareLaunchArgument('scene'),
        DeclareLaunchArgument('robot_urdf'),
        DeclareLaunchArgument('robot_resource_path'),
        DeclareLaunchArgument('output_dir', default_value='/tmp/robot_task_outputs'),
        DeclareLaunchArgument('ros_domain_id', default_value='121'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        SetEnvironmentVariable(
            name='ROS_DOMAIN_ID',
            value=LaunchConfiguration('ros_domain_id'),
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=robot_resource_path,
        ),
        SetEnvironmentVariable(
            name='IGN_GAZEBO_RESOURCE_PATH',
            value=robot_resource_path,
        ),
        SetEnvironmentVariable(
            name='LIBGL_ALWAYS_SOFTWARE',
            value='1',
        ),
        SetEnvironmentVariable(
            name='MESA_LOADER_DRIVER_OVERRIDE',
            value='llvmpipe',
        ),
        SetEnvironmentVariable(
            name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
            value='/opt/ros/jazzy/lib',
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=str(Path(get_package_prefix('robot_attachment_system'))/'lib') +
                  ':/opt/ros/jazzy/opt/gz_sim_vendor/lib:'
                  '/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins:'
                  '/opt/ros/jazzy/lib',
        ),
        SetEnvironmentVariable(
            name='LD_LIBRARY_PATH',
            value=GZ_VENDOR_LIBS + ':/opt/ros/jazzy/lib:' + str(Path(get_package_prefix('robot_attachment_system'))/'lib'),
        ),
        SetEnvironmentVariable(
            name='GZ_CONFIG_PATH',
            value='/opt/ros/jazzy/opt/gz_sim_vendor/share/gz:/opt/ros/jazzy/opt/gz_tools_vendor/share/gz',
        ),
        OpaqueFunction(function=_prepare_robot_sdf),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'base_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_panda_link0',
            arguments=['--x', '0.3', '--y', '-0.85', '--z', '0.25', '--frame-id', 'base_link', '--child-frame-id', 'panda_link0'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_camera_body',
            arguments=['--x', '0.423', '--y', '-0.5648', '--z', '1.285', '--roll', '-0.13626926', '--pitch', '0.69396309', '--yaw', '1.72452096', '--frame-id', 'world', '--child-frame-id', 'overhead_camera/camera_link/rgb_camera'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_body_to_optical',
            arguments=['0', '0', '0', '-1.57079632679', '0', '-1.57079632679', 'overhead_camera/camera_link/rgb_camera', 'camera_color_optical_frame'],
            output='screen',
        ),
        # Give robot_state_publisher time to publish the controller-ready
        # description before gz_ros_control starts subscribing to it.  This
        # removes the nondeterministic startup race seen in clean WSL runs.
        TimerAction(
            period=5.0,
            condition=IfCondition(LaunchConfiguration('start_gazebo')),
            actions=[ExecuteProcess(
                cmd=[GZ_CLI, 'sim', '-s', '-r', '--headless-rendering', str(COMBINED_SCENE)],
                output='screen',
            )],
        ),
        OpaqueFunction(function=_robot_state_publisher),
        Node(package='tf2_ros', executable='static_transform_publisher', name='wrist_tool_alias',
             arguments=['--frame-id','panda_link7','--child-frame-id','tool0','--x','0','--y','0','--z','0'], output='screen'),
        TimerAction(period=8.0, actions=[ExecuteProcess(
            cmd=['python3','-m','robot_book_task.runtime_monitor','--ros-args','-p',['output_dir:=',output_dir]], output='screen')]),
        TimerAction(
            period=7.0,
            actions=[ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_image', 'image_bridge', '/camera/image_raw'],
                output='screen',
            )],
        ),
        TimerAction(
            period=8.0,
            actions=[Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                parameters=[{'config_file': str(GENERATED_BRIDGE)}],
                output='screen',
            )],
        ),
        TimerAction(
            period=8.5,
            actions=[Node(
                package='robot_book_task',
                executable='runtime_attachment_driver',
                parameters=[{'output_dir': output_dir}],
                output='screen',
            )],
        ),
        TimerAction(
            period=2.0,
            actions=[Node(
                package='robot_book_task',
                executable='collision_audit',
                parameters=[{'duration_sec': 1800.0}, {'output_dir': output_dir}],
                output='screen',
            )],
        ),
    ])
