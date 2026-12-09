import pathlib
import yaml
import rclpy
from rclpy.node import Node

class InputValidator(Node):
    def __init__(self):
        super().__init__('input_validator')
        self.declare_parameter('input_dir', '')
        input_dir = pathlib.Path(self.get_parameter('input_dir').value)
        # Only public inputs are validated here. Ground-truth poses, reference
        # trajectories, and official evaluation results are private and must
        # never be required or loaded by the submitted package.
        required = [
            'camera_intrinsics.yaml',
            'camera_to_base.yaml',
            'camera_observation_manifest.yaml',
            'camera_body_to_optical.yaml',
            'task_requirements.yaml',
            'book_catalog.yaml',
            'library_scene_jazzy.sdf',
            'slot_layout.yaml',
            'camera_capture_manifest.json',
        ]
        missing = [name for name in required if not (input_dir / name).exists()]
        if missing:
            self.get_logger().error('Missing input files: ' + ', '.join(missing))
            raise RuntimeError('Input validation failed')
        import hashlib
        import json
        import xml.etree.ElementTree as ET
        from scipy.spatial.transform import Rotation
        import numpy as np
        capture=json.loads((input_dir/'camera_capture_manifest.json').read_text())
        if hashlib.sha256((input_dir/'target_book_images/frame_0000.png').read_bytes()).hexdigest()!=capture['image_sha256']:
            raise RuntimeError('Camera observation hash mismatch')
        calibration=yaml.safe_load((input_dir/'camera_to_base.yaml').read_text())
        body=ET.parse(input_dir/'library_scene_jazzy.sdf').findtext('./world/model[@name="overhead_camera"]/link/pose')
        body=np.array([float(v) for v in body.split()])
        optical=Rotation.from_euler('xyz',body[3:])*Rotation.from_euler('xyz',[-np.pi/2,0,-np.pi/2])
        if np.linalg.norm(body[:3]-calibration['translation_m'])>1e-6 or (optical.inv()*Rotation.from_quat(calibration['rotation_xyzw'])).magnitude()>1e-6:
            raise RuntimeError('Scene body and optical calibration disagree')
        with open(input_dir / 'task_requirements.yaml', encoding='utf-8') as f:
            req = yaml.safe_load(f)
        with open(input_dir / 'book_catalog.yaml', encoding='utf-8') as f:
            catalog = yaml.safe_load(f)
        target_book_id = req.get('target_book_id')
        catalog_ids = {book.get('book_id') for book in catalog.get('books', [])}
        if target_book_id not in catalog_ids:
            raise RuntimeError(f'Target book {target_book_id!r} is not present in book_catalog.yaml')
        if not req.get('target_slot_id'):
            raise RuntimeError('task_requirements.yaml must define target_slot_id')
        if req.get('trajectory_interface') != 'control_msgs/action/FollowJointTrajectory':
            raise RuntimeError('task_requirements.yaml must require FollowJointTrajectory action execution')
        if not req.get('required_execution_evidence'):
            raise RuntimeError('task_requirements.yaml must define required execution evidence')
        if req.get('attachment_mode') != 'gazebo_runtime_fixed_joint_on_persistent_gazebo_entity':
            raise RuntimeError('task_requirements.yaml must define the persistent-entity attachment policy')
        self.get_logger().info(
            f"Public input validation passed for {target_book_id} -> {req['target_slot_id']}"
        )

def main(args=None):
    rclpy.init(args=args)
    node = InputValidator()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
