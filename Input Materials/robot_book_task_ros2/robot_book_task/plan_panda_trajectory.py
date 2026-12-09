import csv
import json
import math
import time
from scipy.spatial.transform import Rotation
from pathlib import Path

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, RobotState, PlanningScene, CollisionObject, PlanningSceneWorld
from moveit_msgs.srv import GetPositionIK, ApplyPlanningScene
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from robot_book_task.public_planning_scene import load_public_scene


class PandaTrajectoryPlanner(Node):
    def __init__(self):
        super().__init__('panda_trajectory_planner')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.declare_parameter('target_pose_file', '')
        self.client = ActionClient(self, MoveGroup, '/move_action')
        self.measured_joints = {}
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)

    def on_joints(self, message):
        self.measured_joints.update(zip(message.name, message.position))

    def run(self):
        # MoveIt may finish loading after its action name appears in the ROS
        # graph; allow DDS discovery and the planning scene monitor to settle.
        if not self.client.wait_for_server(timeout_sec=120.0):
            raise RuntimeError('MoveGroup action /move_action was not available')

        names = [f'panda_joint{i}' for i in range(1, 8)]
        load_public_scene(self)
        deadline = time.monotonic() + 15.0
        while not all(n in self.measured_joints for n in names) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not all(n in self.measured_joints for n in names):
            raise RuntimeError('Missing actual joint states for planning start')
        start = [float(self.measured_joints[n]) for n in names]
        complete_state = JointState(name=list(self.measured_joints),position=[float(v) for v in self.measured_joints.values()])
        target_pose_file = str(self.get_parameter('target_pose_file').value)
        if not target_pose_file:
            raise RuntimeError('target_pose_file must be supplied from the perception transform output')
        target_pose = json.loads(Path(target_pose_file).read_text(encoding='utf-8'))
        target_position = target_pose['position_m']
        # Protect the observed book during the entire approach. Ignoring this
        # dynamic obstacle allowed random OMPL routes to push it before grasp.
        book = CollisionObject(id='book_017',operation=CollisionObject.ADD)
        book.header.frame_id = 'panda_link0'
        book.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.09,.06,.31])]
        observed = Pose()
        observed.position.x=float(target_position[0])-.3
        observed.position.y=float(target_position[1])+.85
        observed.position.z=float(target_position[2])-.25
        observed.orientation.x,observed.orientation.y,observed.orientation.z,observed.orientation.w=map(float,target_pose['orientation_xyzw'])
        book.primitive_poses=[observed]
        scene_client=self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        if not scene_client.wait_for_service(timeout_sec=20):
            raise RuntimeError('Planning scene service unavailable')
        update=scene_client.call_async(ApplyPlanningScene.Request(scene=PlanningScene(is_diff=True,world=PlanningSceneWorld(collision_objects=[book]))))
        rclpy.spin_until_future_complete(self,update,timeout_sec=20)
        if not update.done() or not update.result().success:
            raise RuntimeError('Cannot protect the detected book during approach')
        ik_goal = None
        ik_client = self.create_client(GetPositionIK, '/compute_ik')
        if ik_client.wait_for_service(timeout_sec=20.0):
            ik_request = GetPositionIK.Request()
            ik_request.ik_request.group_name = 'panda_arm'
            ik_request.ik_request.ik_link_name = 'panda_link7'
            ik_request.ik_request.pose_stamped.header.frame_id = 'panda_link0'
            ik_request.ik_request.robot_state.joint_state = complete_state
            ik_request.ik_request.robot_state.is_diff = True
            ik_request.ik_request.avoid_collisions = True
            ik_request.ik_request.timeout.sec = 1
            for offset in [(-.09,-.09,.025),(-0.08, -0.08, 0.04), (-0.09, -0.08, 0.), (-0.07, -0.10, 0.04), (0., -0.10, 0.04)]:
                for rpy in [(0,0,0), (3.14159,0,0), (0,1.5708,0), (1.5708,0,0), (-1.5708,0,0), (0,0,1.5708), (3.14159,0,1.5708), (0,-1.5708,0)]:
                    pose = ik_request.ik_request.pose_stamped.pose
                    pose.position.x = float(target_position[0]) + offset[0] - 0.3
                    pose.position.y = float(target_position[1]) + offset[1] + 0.85
                    pose.position.z = float(target_position[2]) + offset[2] - 0.25
                    quat = Rotation.from_euler('xyz', rpy).as_quat()
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quat)
                    future = ik_client.call_async(ik_request)
                    rclpy.spin_until_future_complete(self, future, timeout_sec=5)
                    response = future.result() if future.done() else None
                    if response is not None and response.error_code.val == 1:
                        sol = dict(zip(response.solution.joint_state.name, response.solution.joint_state.position))
                        if all(n in sol for n in names):
                            ik_goal = [sol[n] for n in names]
                            self.get_logger().info(f'Collision-free grasp IK offset={offset}, rpy={rpy}')
                            break
                if ik_goal is not None:
                    break
        if ik_goal is None:
            raise RuntimeError('No collision-free grasp IK found around the detected book')
        goal = MoveGroup.Goal()
        goal.request.group_name = 'panda_arm'
        goal.request.pipeline_id = 'ompl'
        goal.request.planner_id = 'RRTConnectkConfigDefault'
        goal.request.num_planning_attempts = 3
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = .2
        goal.request.max_acceleration_scaling_factor = .2
        start_state = RobotState()
        start_state.joint_state = complete_state
        start_state.is_diff = True
        goal.request.start_state = start_state
        constraints = Constraints()
        if ik_goal is not None:
            for name, value in zip(names, ik_goal):
                constraint = JointConstraint()
                constraint.joint_name = name
                constraint.position = float(value)
                constraint.tolerance_above = 0.001
                constraint.tolerance_below = 0.001
                constraint.weight = 1.0
                constraints.joint_constraints.append(constraint)
        goal.request.goal_constraints = [constraints]
        # Planning and native Gazebo execution are separate evidence stages.
        # The native Gazebo trajectory executor publishes the resulting plan
        # after this node has written and validated the CSV.
        goal.planning_options.plan_only = True

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('MoveGroup goal was rejected')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        trajectory = result.planned_trajectory.joint_trajectory
        if result.error_code.val != 1 or not trajectory.points:
            raise RuntimeError(f'MoveIt planning failed: {result.error_code.val}')

        output_dir = Path(str(self.get_parameter('output_dir').value))
        output_dir.mkdir(parents=True, exist_ok=True)
        output_path = output_dir / 'planned_trajectory.csv'
        raw_times = [float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9 for point in trajectory.points]
        raw_positions = [list(point.positions) for point in trajectory.points]
        duration = raw_times[-1]
        # Emit only complete 0.01 s samples so every adjacent timestamp has
        # exactly the required spacing; omit a possible fractional tail.
        sample_count = max(2, int(math.floor(duration / 0.01)) + 1)
        samples = []
        for sample_index in range(sample_count):
            t = sample_index * 0.01
            upper = next((i for i, value in enumerate(raw_times) if value >= t), len(raw_times) - 1)
            lower = max(0, upper - 1)
            if upper == lower or raw_times[upper] <= raw_times[lower]:
                ratio = 0.0
            else:
                ratio = (t - raw_times[lower]) / (raw_times[upper] - raw_times[lower])
            position = [
                raw_positions[lower][joint] + ratio * (raw_positions[upper][joint] - raw_positions[lower][joint])
                for joint in range(len(names))
            ]
            samples.append((t, position))
        velocities = []
        for index, (t, position) in enumerate(samples):
            if index == 0:
                next_position = samples[1][1]
                dt = samples[1][0] - t
                velocity = [(b - a) / dt for a, b in zip(position, next_position)]
            else:
                previous_position = samples[index - 1][1]
                dt = t - samples[index - 1][0]
                velocity = [(a - b) / dt for a, b in zip(position, previous_position)]
            velocities.append(velocity)
        with output_path.open('w', newline='', encoding='utf-8') as handle_out:
            writer = csv.writer(handle_out)
            writer.writerow([
                'time_sec',
                *names,
                *[f'{name}_velocity_rad_s' for name in names],
            ])
            for (seconds, position), velocity in zip(samples, velocities):
                writer.writerow([
                    f'{seconds:.6f}',
                    *[f'{value:.9f}' for value in position],
                    *[f'{value:.9f}' for value in velocity],
                ])
        self.get_logger().info(f'Planning succeeded; wrote {output_path}')


def main(args=None):
    rclpy.init(args=args)
    node = PandaTrajectoryPlanner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
