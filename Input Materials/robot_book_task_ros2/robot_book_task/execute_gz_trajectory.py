import csv
import json
import time
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from action_msgs.msg import GoalStatus


class GazeboTrajectoryExecutor(Node):
    """Execute a planned trajectory through the ros2_control controller."""

    JOINTS = [f'panda_joint{i}' for i in range(1, 8)]

    def __init__(self):
        super().__init__('gazebo_trajectory_executor')
        self.declare_parameter('trajectory_file', '')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.declare_parameter('action_name', '/panda_arm_controller/follow_joint_trajectory')
        self.declare_parameter('time_scale', 5.0)
        self.client = ActionClient(
            self, FollowJointTrajectory,
            str(self.get_parameter('action_name').value),
        )
        self.motion_samples = []
        self.motion_records = []
        self.feedback_records = []
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 20)

    def _joint_state_cb(self, message):
        values = {name: float(value) for name, value in zip(message.name, message.position)}
        arm = {joint: values[joint] for joint in self.JOINTS if joint in values}
        if len(arm) == len(self.JOINTS):
            self.motion_samples.append(arm)
            self.motion_records.append({'stamp_sec': message.header.stamp.sec + message.header.stamp.nanosec / 1e9, 'position_rad': arm})

    def _feedback_cb(self, feedback):
        m = feedback.feedback
        self.feedback_records.append({'stamp_sec': m.header.stamp.sec + m.header.stamp.nanosec/1e9,
            'desired_position_rad':list(m.desired.positions), 'actual_position_rad':list(m.actual.positions),
            'error_position_rad':list(m.error.positions)})

    def run(self):
        path = Path(str(self.get_parameter('trajectory_file').value))
        with path.open(newline='', encoding='utf-8') as stream:
            rows = list(csv.DictReader(stream))
        required = ['time_sec'] + list(self.JOINTS)
        if not rows or any(key not in rows[0] for key in required):
            raise RuntimeError('Trajectory file does not contain the required Panda position columns')

        msg = JointTrajectory()
        msg.joint_names = list(self.JOINTS)
        time_scale = float(self.get_parameter('time_scale').value)
        if time_scale < 1.0:
            raise RuntimeError('time_scale must be at least 1')
        for index, row in enumerate(rows):
            point = JointTrajectoryPoint()
            point.positions = [float(row[joint]) for joint in self.JOINTS]
            if index + 1 < len(rows):
                next_row = rows[index + 1]
                dt = max(1e-3, float(next_row['time_sec']) - float(row['time_sec']))
                point.velocities = [
                    (float(next_row[joint]) - point.positions[j]) / (dt * time_scale)
                    for j, joint in enumerate(self.JOINTS)
                ]
            else:
                point.velocities = [0.0] * len(self.JOINTS)
            elapsed = max(0.0, float(row['time_sec'])) * time_scale
            point.time_from_start.sec = int(elapsed)
            point.time_from_start.nanosec = int(round((elapsed - int(elapsed)) * 1e9))
            msg.points.append(point)

        # Controller activation can lag the action name in the ROS graph while
        # gz_ros_control finishes its first update cycle.
        if not self.client.wait_for_server(timeout_sec=120.0):
            raise RuntimeError('FollowJointTrajectory action server is unavailable')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        send_future = self.client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('FollowJointTrajectory goal was rejected')
        result_future = handle.get_result_async()
        deadline = time.monotonic() + max(120.0, float(rows[-1]['time_sec']) * time_scale * 10.0 + 30.0)
        while not result_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
        result = result_future.result() if result_future.done() else None
        action_code = result.result.error_code if result else None
        succeeded = result is not None and result.status == GoalStatus.STATUS_SUCCEEDED and action_code == 0
        final_error = (max(abs(self.motion_samples[-1][j] - p) for j, p in zip(self.JOINTS, msg.points[-1].positions))
                       if self.motion_samples else None)
        succeeded = succeeded and final_error is not None and final_error <= 0.03
        action_status = 'succeeded' if succeeded else ('timeout' if result is None else 'failed')
        output_dir = Path(str(self.get_parameter('output_dir').value))
        output_dir.mkdir(parents=True, exist_ok=True)
        phase = 'retreat' if 'retreat' in path.stem else ('place' if 'place' in path.stem else 'pickup')
        if self.motion_samples:
            (output_dir / 'joint_state_motion_evidence.json').write_text(json.dumps({
                'topic': '/joint_states',
                'sample_count': len(self.motion_samples),
                'samples': self.motion_records,
                'first_position_rad': self.motion_samples[0],
                'last_position_rad': self.motion_samples[-1],
                'range_rad': {
                    joint: max(sample[joint] for sample in self.motion_samples) -
                    min(sample[joint] for sample in self.motion_samples)
                    for joint in self.JOINTS
                },
            }, indent=2), encoding='utf-8')
            (output_dir / f'joint_state_motion_{phase}.json').write_text(
                (output_dir / 'joint_state_motion_evidence.json').read_text(), encoding='utf-8')
            phase_records = {name:json.loads((output_dir/f'joint_state_motion_{name}.json').read_text())
                             for name in ('pickup','place','retreat') if (output_dir/f'joint_state_motion_{name}.json').exists()}
            all_samples = [s for record in phase_records.values() for s in record['samples']]
            (output_dir/'joint_state_motion_evidence.json').write_text(json.dumps({
                'topic':'/joint_states','phases':phase_records,'sample_count':len(all_samples),'samples':all_samples,
                'range_rad':{j:max(s['position_rad'][j] for s in all_samples)-min(s['position_rad'][j] for s in all_samples) for j in self.JOINTS}},indent=2))
        report = {
                'phase': phase,
                'action_name': str(self.get_parameter('action_name').value),
                'waypoints_sent': len(msg.points),
                'execution_time_scale': time_scale,
                'joint_names': self.JOINTS,
                'execution_status': action_status,
                'action_result_error_code': action_code,
                'action_status_code': result.status if result else None,
                'max_final_joint_error_rad': final_error,
                'native_gazebo_actuation': False,
                'verification_required': 'independent_joint_states_and_model_pose_readback',
                'feedback':self.feedback_records,
                'final_measured_position_rad':self.motion_samples[-1] if self.motion_samples else None,
            }
        (output_dir / f'execution_{phase}.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        phases = []
        for name in ('pickup', 'place', 'retreat'):
            saved = output_dir / f'execution_{name}.json'
            if saved.exists():
                phases.append(json.loads(saved.read_text()))
        aggregate = dict(report, phases=phases)
        (output_dir / 'execution_report.json').write_text(json.dumps(aggregate, indent=2), encoding='utf-8')
        if not succeeded:
            if result is None:
                handle.cancel_goal_async()
            raise RuntimeError(f'Trajectory action {action_status}: {action_code}')
        self.get_logger().info(
            f"Executed {len(msg.points)} waypoints through "
            f"{self.get_parameter('action_name').value}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = GazeboTrajectoryExecutor()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
