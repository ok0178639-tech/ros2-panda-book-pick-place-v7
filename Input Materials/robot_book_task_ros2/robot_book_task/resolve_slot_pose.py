import json
import re
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import yaml


class SlotPoseResolver(Node):
    """Derive a shelf slot pose from public geometry and numbering rules."""

    def __init__(self):
        super().__init__('slot_pose_resolver')
        self.declare_parameter('requirements_file', '')
        self.declare_parameter('slot_layout_file', '')
        self.declare_parameter('output_topic', '/target_slot/pose')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.publisher = self.create_publisher(
            PoseStamped, str(self.get_parameter('output_topic').value), 10)

    def run(self):
        requirements = yaml.safe_load(Path(str(self.get_parameter('requirements_file').value)).read_text())
        layout = yaml.safe_load(Path(str(self.get_parameter('slot_layout_file').value)).read_text())
        match = re.fullmatch(r'shelf_slot_(\d{2})_(\d{2})', requirements['target_slot_id'])
        if not match:
            raise ValueError('Unsupported shelf slot identifier')
        row, column = int(match.group(1)), int(match.group(2))
        geometry = layout['geometry']
        rows = int(layout['numbering']['row_count'])
        columns = int(layout['numbering']['column_count'])
        if not (1 <= row <= rows and 1 <= column <= columns):
            raise ValueError('Shelf slot is outside the public layout')
        width = (geometry['shelf_inner_x_max_m'] - geometry['shelf_inner_x_min_m']) / columns
        x = geometry['shelf_inner_x_min_m'] + (column - 0.5) * width
        y = (geometry['shelf_back_y_m']
             - layout['book_clearance']['book_half_depth_m']
             - layout['book_clearance']['minimum_back_clearance_m'])
        # The top surface is the listed shelf centre plus half its thickness;
        # the book height and clearance come from the public robot/task files.
        shelf_z = geometry['shelf_surface_z_m'][row - 1]
        z = shelf_z + 0.15 + geometry['slot_clearance_m']
        message = PoseStamped()
        message.header.frame_id = str(layout['frame_id'])
        message.pose.position.x = float(x)
        message.pose.position.y = float(y)
        message.pose.position.z = float(z)
        message.pose.orientation.w = 1.0
        self.publisher.publish(message)
        output_dir = Path(str(self.get_parameter('output_dir').value))
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'slot_pose_world.json').write_text(json.dumps({
            'slot_id': requirements['target_slot_id'],
            'frame_id': layout['frame_id'],
            'position_m': [float(x), float(y), float(z)],
            'orientation_xyzw': [0.0, 0.0, 0.0, 1.0],
        }, indent=2), encoding='utf-8')
        self.get_logger().info(f'Resolved {requirements["target_slot_id"]} from public shelf layout')


def main(args=None):
    rclpy.init(args=args)
    node = SlotPoseResolver()
    try:
        node.run()
        rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
