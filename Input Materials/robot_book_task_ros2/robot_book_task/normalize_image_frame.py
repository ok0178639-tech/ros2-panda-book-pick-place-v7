import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ImageFrameNormalizer(Node):
    """Republish the Gazebo image with the task-standard camera frame name."""

    def __init__(self):
        super().__init__('image_frame_normalizer')
        self.declare_parameter('input_topic', '/camera/image_raw')
        self.declare_parameter('output_topic', '/camera/image_normalized')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        self.frame_id = str(self.get_parameter('frame_id').value)
        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.publisher = self.create_publisher(Image, output_topic, 10)
        self.subscription = self.create_subscription(
            Image, input_topic, self.callback, qos_profile_sensor_data
        )
        self.get_logger().info(f'Normalizing {input_topic} -> {output_topic} with frame {self.frame_id}')

    def callback(self, message: Image) -> None:
        normalized = copy.copy(message)
        normalized.header = copy.copy(message.header)
        normalized.header.frame_id = self.frame_id
        self.publisher.publish(normalized)


def main(args=None):
    rclpy.init(args=args)
    node = ImageFrameNormalizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
