import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from pathlib import Path
import yaml
import json
import math
from scipy.spatial.transform import Rotation


def rotate_by_quaternion(vector, quaternion):
    x, y, z, w = quaternion
    vx, vy, vz = vector
    # The calibration quaternion maps optical-frame vectors into base_link.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class TargetPoseTransformer(Node):
    """Apply the public camera-to-base calibration for the fixed task scene."""

    def __init__(self):
        super().__init__('target_pose_transformer')
        self.declare_parameter('input_topic', '/target_book/pose_camera')
        self.declare_parameter('output_topic', '/target_book/pose_base')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        calibration = yaml.safe_load(Path(str(self.get_parameter('calibration_file').value)).read_text())
        if calibration.get('parent_frame') != 'base_link':
            raise ValueError('camera calibration parent_frame must be base_link')
        self.child_frame = str(calibration['child_frame'])
        self.translation = tuple(float(v) for v in calibration['translation_m'])
        self.rotation = tuple(float(v) for v in calibration['rotation_xyzw'])
        self.publisher = self.create_publisher(PoseStamped, output_topic, 10)
        self.subscription = self.create_subscription(PoseStamped, input_topic, self.callback, 10)
        self.get_logger().info(f'Transforming {input_topic} -> {output_topic}')

    def callback(self, message: PoseStamped) -> None:
        transformed = PoseStamped()
        transformed.header = message.header
        if message.header.frame_id != self.child_frame:
            self.get_logger().warning(
                f'Ignoring pose in unexpected frame {message.header.frame_id}')
            return
        transformed.header.frame_id = 'base_link'
        camera_position = (
            message.pose.position.x,
            message.pose.position.y,
            message.pose.position.z,
        )
        # translation is the optical-camera origin expressed in base_link;
        # rotation maps an optical-frame vector into base_link.
        rotated = rotate_by_quaternion(camera_position, self.rotation)
        base_position = tuple(a + b for a, b in zip(self.translation, rotated))
        transformed.pose = message.pose
        transformed.pose.position.x = base_position[0]
        transformed.pose.position.y = base_position[1]
        transformed.pose.position.z = base_position[2]
        q = message.pose.orientation
        world_q = (Rotation.from_quat(self.rotation) * Rotation.from_quat([q.x,q.y,q.z,q.w])).as_quat()
        transformed.pose.orientation.x, transformed.pose.orientation.y, transformed.pose.orientation.z, transformed.pose.orientation.w = map(float,world_q)
        self.publisher.publish(transformed)
        output_dir = Path(str(self.get_parameter('output_dir').value))
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'target_pose_world.json').write_text(json.dumps({
            'frame_id': 'world',
            'source_transform_frame': 'base_link (coincident with world in the public TF tree)',
            'position_m': [transformed.pose.position.x, transformed.pose.position.y, transformed.pose.position.z],
            'orientation_xyzw': [transformed.pose.orientation.x, transformed.pose.orientation.y,
                                 transformed.pose.orientation.z, transformed.pose.orientation.w],
            'source_frame': message.header.frame_id,
        }, indent=2), encoding='utf-8')


def main(args=None):
    rclpy.init(args=args)
    node = TargetPoseTransformer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
