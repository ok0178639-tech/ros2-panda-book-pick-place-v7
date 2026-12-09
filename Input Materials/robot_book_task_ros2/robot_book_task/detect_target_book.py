import math
import json
import numpy as np
import yaml
from robot_book_task.vision_geometry import locate_book, fit_box
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class TargetBookDetector(Node):
    """Deterministic lightweight detector for the single simulated target book."""

    def __init__(self):
        super().__init__('target_book_detector')
        self.declare_parameter('target_book_id', 'book_017')
        self.declare_parameter('image_topic', '/camera/image_raw_file')
        self.declare_parameter('pose_topic', '/target_book/pose_camera')
        self.declare_parameter('status_topic', '/target_book/detection_status')
        self.declare_parameter('fx', 525.0)
        self.declare_parameter('fy', 525.0)
        self.declare_parameter('cx', 320.0)
        self.declare_parameter('cy', 240.0)
        self.declare_parameter('book_height_m', 0.30)
        self.declare_parameter('min_pixels', 150)
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.declare_parameter('intrinsics_file', '')
        self.declare_parameter('calibration_file', '')
        self.intrinsics = yaml.safe_load(Path(self.get_parameter('intrinsics_file').value).read_text())
        self.calibration = yaml.safe_load(Path(self.get_parameter('calibration_file').value).read_text())

        self.book_id = str(self.get_parameter('target_book_id').value)
        self.fx = float(self.get_parameter('fx').value)
        self.fy = float(self.get_parameter('fy').value)
        self.cx = float(self.get_parameter('cx').value)
        self.cy = float(self.get_parameter('cy').value)
        self.book_height_m = float(self.get_parameter('book_height_m').value)
        self.min_pixels = int(self.get_parameter('min_pixels').value)
        pose_topic = str(self.get_parameter('pose_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)
        image_topic = str(self.get_parameter('image_topic').value)

        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.status_pub = self.create_publisher(String, status_topic, 10)
        # The normalized stream is a reliable ROS task stream, even when its
        # upstream source is Gazebo sensor data. Use compatible default QoS so
        # the detector cannot silently miss normalized frames.
        self.image_sub = self.create_subscription(Image, image_topic, self.image_callback, 10)
        self.last_report = None
        self.get_logger().info(f'Detecting {self.book_id} from {image_topic}')

    def image_callback(self, image: Image) -> None:
        if image.encoding.lower() not in ('rgb8', 'bgr8'):
            self.publish_status(f'INVALID_ENCODING:{image.encoding}')
            return
        width, height = image.width, image.height
        rgb = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(height, image.step)[:,:width*3].reshape(height,width,3)
        if image.encoding.lower() == 'bgr8':
            rgb = rgb[:,:,::-1]
        try:
            (x0,y0,x1,y1), area = locate_book(rgb)
            center, geometry = fit_box([x0,y0,x1,y1], self.intrinsics, self.calibration)
        except ValueError as error:
            self.publish_status(f'NOT_DETECTED:{self.book_id}:{error}')
            return
        box_height = max(1, y1 - y0 + 1)
        u = 0.5 * (x0 + x1)
        v = 0.5 * (y0 + y1)
        depth = center[2]
        pose = PoseStamped()
        pose.header = image.header
        pose.header.frame_id = 'camera_color_optical_frame'
        pose.pose.position.z = depth
        pose.pose.position.x = center[0]
        pose.pose.position.y = center[1]
        # The box fit uses upright world edges; express that orientation in
        # the optical frame rather than inventing a camera-aligned book pose.
        q = np.array(self.calibration['rotation_xyzw'], dtype=float)
        q[:3] *= -1
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w = map(float,q)
        self.pose_pub.publish(pose)
        report = f'DETECTED:{self.book_id}:bbox={x0},{y0},{x1},{y1}:depth_m={depth:.4f}'
        self.publish_status(report)
        output_dir = Path(str(self.get_parameter('output_dir').value))
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'detection_result.json').write_text(json.dumps({
            'book_id': self.book_id,
            'detection_status': 'detected',
            'image_frame_id': image.header.frame_id,
            'bounding_box_px': [x0, y0, x1, y1],
            'centroid_px': [u, v],
            'estimated_depth_m': depth,
            'geometry_fit': geometry,
            'target_pixel_count': area,
        }, indent=2), encoding='utf-8')
        if report != self.last_report:
            self.get_logger().info(report)
            self.last_report = report

    def publish_status(self, value: str) -> None:
        message = String()
        message.data = value
        self.status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = TargetBookDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
