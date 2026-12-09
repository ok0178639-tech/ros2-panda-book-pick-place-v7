from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class FileImagePublisher(Node):
    def __init__(self):
        super().__init__('file_image_publisher')
        self.declare_parameter('image_path', '')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.declare_parameter('topic', '/camera/image_raw_file')
        self.declare_parameter('rate_hz', 2.0)
        path = Path(str(self.get_parameter('image_path').value))
        if not path.exists():
            raise FileNotFoundError(path)
        try:
            from PIL import Image as PilImage
        except ImportError as exc:
            raise RuntimeError('Install python3-pil before running file_image_publisher') from exc
        image = PilImage.open(path).convert('RGB')
        self.width, self.height = image.size
        self.data = bytes(image.tobytes())
        self.frame_id = str(self.get_parameter('frame_id').value)
        topic = str(self.get_parameter('topic').value)
        self.publisher = self.create_publisher(Image, topic, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.publish_image)
        self.get_logger().info(f'Publishing {path} as {topic}')

    def publish_image(self):
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.height = self.height
        message.width = self.width
        message.encoding = 'rgb8'
        message.step = self.width * 3
        message.data = list(self.data)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = FileImagePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
