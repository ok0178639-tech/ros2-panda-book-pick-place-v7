"""Save unmodified Gazebo RGB pixels and the matching sensor intrinsics."""
import hashlib
import json
import time
from pathlib import Path
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from tf2_ros import Buffer, TransformListener


def main(args=None):
    rclpy.init(args=args)
    node = Node('capture_authoritative_observation')
    node.declare_parameter('output_dir', '/tmp/observation')
    node.declare_parameter('timeout_sec', 120.)
    frames = {}
    node.create_subscription(Image, '/camera/image_raw', lambda m: frames.update(image=m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/camera_info', lambda m: frames.update(info=m), qos_profile_sensor_data)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        deadline = time.monotonic() + float(node.get_parameter('timeout_sec').value)
        while not all(k in frames for k in ('image', 'info')) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not all(k in frames for k in ('image', 'info')):
            raise RuntimeError(f'Camera streams incomplete: {list(frames)}')
        msg, info = frames['image'], frames['info']
        if msg.encoding.lower() not in ('rgb8', 'bgr8'):
            raise RuntimeError(f'Unexpected camera encoding: {msg.encoding}')
        data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        data = data[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(data, cv2.COLOR_RGB2BGR) if msg.encoding.lower() == 'rgb8' else data
        out = Path(node.get_parameter('output_dir').value)
        out.mkdir(parents=True, exist_ok=True)
        target = out / 'frame_0000.png'
        if not cv2.imwrite(str(target), bgr):
            raise RuntimeError('Cannot save captured frame')
        intrinsic = {'image_width':int(info.width), 'image_height':int(info.height), 'camera_matrix':dict(zip(('fx','fy','cx','cy'),map(float,[info.k[0],info.k[4],info.k[2],info.k[5]]))), 'distortion_model':info.distortion_model, 'distortion_coefficients':list(info.d), 'frame_id':'camera_color_optical_frame'}
        (out / 'camera_intrinsics.yaml').write_text(yaml.safe_dump(intrinsic, sort_keys=False))
        transform = buffer.lookup_transform('world', 'camera_color_optical_frame', rclpy.time.Time())
        t,q = transform.transform.translation, transform.transform.rotation
        record = {'source':'live_gazebo_rgb_and_camera_info', 'image_stamp_sec':msg.header.stamp.sec + msg.header.stamp.nanosec/1e9, 'camera_info_stamp_sec':info.header.stamp.sec + info.header.stamp.nanosec/1e9, 'original_image_frame_id':msg.header.frame_id, 'image_sha256':hashlib.sha256(target.read_bytes()).hexdigest(), 'translation_m':[t.x,t.y,t.z], 'rotation_xyzw':[q.x,q.y,q.z,q.w], 'intrinsics':intrinsic}
        (out / 'capture_manifest.json').write_text(json.dumps(record, indent=2))
        node.get_logger().info(f'Saved actual Gazebo RGB and CameraInfo to {out}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
