"""Load the authoritative public box obstacles into MoveIt's robot frame."""
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents, AllowedCollisionEntry, LinkPadding
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive


def load_public_scene(node, allow_pickup_support=False):
    source = Path(__file__).resolve().parents[2] / 'inputs' / 'library_scene_jazzy.sdf'
    root = ET.parse(source).getroot()
    scene = PlanningScene(is_diff=True)
    scene.link_padding = [LinkPadding(link_name=n,padding=.003 if n in ('panda_link7','panda_hand') else .01) for n in
                          [f'panda_link{i}' for i in range(1,8)]+['panda_hand','panda_leftfinger','panda_rightfinger']]
    for model in root.findall('./world/model'):
        if model.findtext('static') != 'true':
            continue
        model_pose = [float(x) for x in model.findtext('pose', '0 0 0 0 0 0').split()]
        if any(abs(v) > 1e-8 for v in model_pose[3:]):
            raise RuntimeError('Rotated obstacle models require explicit transform support')
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                size = collision.findtext('./geometry/box/size')
                if not size:
                    continue
                cp = [float(x) for x in collision.findtext('pose', '0 0 0 0 0 0').split()]
                if any(abs(v) > 1e-8 for v in cp[3:]):
                    raise RuntimeError('Rotated obstacles require explicit transform support')
                obj = CollisionObject()
                obj.header.frame_id = 'panda_link0'
                obj.id = model.get('name') + '/' + collision.get('name')
                obj.operation = CollisionObject.ADD
                shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(x) for x in size.split()])
                pose = Pose()
                pose.position.x = model_pose[0] + cp[0] - 0.3
                pose.position.y = model_pose[1] + cp[1] + 0.85
                pose.position.z = model_pose[2] + cp[2] - 0.25
                pose.orientation.w = 1.0
                obj.primitives = [shape]
                obj.primitive_poses = [pose]
                scene.world.collision_objects.append(obj)
    get_client = node.create_client(GetPlanningScene, '/get_planning_scene')
    if not get_client.wait_for_service(timeout_sec=20):
        raise RuntimeError('Planning scene readback service unavailable')
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    future = get_client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=20)
    if not future.done() or future.result() is None:
        raise RuntimeError('Cannot read existing collision exemptions')
    acm = future.result().scene.allowed_collision_matrix
    pairs = [('panda_link0', 'robot_pedestal/support')]
    if allow_pickup_support:
        pairs.append(('book_017', 'book_pickup_fixture/collision'))
    for first, second in pairs:
        for name in (first, second):
            if name not in acm.entry_names:
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_names.append(name)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        a, b = acm.entry_names.index(first), acm.entry_names.index(second)
        acm.entry_values[a].enabled[b] = True
        acm.entry_values[b].enabled[a] = True
    scene.allowed_collision_matrix = acm
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    if not client.wait_for_service(timeout_sec=20):
        raise RuntimeError('MoveIt planning scene service unavailable')
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future, timeout_sec=20)
    if not future.done() or not future.result().success:
        raise RuntimeError('MoveIt rejected the public obstacle scene')
    node.get_logger().info(f'Loaded {len(scene.world.collision_objects)} public collision objects')
