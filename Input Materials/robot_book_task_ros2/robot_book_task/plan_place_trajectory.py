"""Collision-checked transport preserving the measured physical grasp."""
import csv
import json
import re
import subprocess
import time
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPositionFK, GetPositionIK, ApplyPlanningScene, GetPlanningScene, GetStateValidity
from moveit_msgs.msg import RobotState, Constraints, JointConstraint, AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents, AllowedCollisionEntry
from robot_book_task.public_planning_scene import load_public_scene


class PlacePlanner(Node):
    def __init__(self):
        super().__init__('panda_place_planner')
        for name in ('slot_pose_file', 'start_trajectory_file'):
            self.declare_parameter(name, '')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.declare_parameter('retreat',False)
        self.joints = {}
        self.create_subscription(JointState, '/joint_states', lambda m: self.joints.update(zip(m.name, m.position)), 20)

    def call(self, typ, name, request):
        client = self.create_client(typ, name)
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError(f'Missing service {name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'Service timed out: {name}')
        return future.result()

    def plan_segment(self, desired, wrist, start, names):
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'panda_arm'
        req.ik_request.ik_link_name = 'panda_link7'
        req.ik_request.pose_stamped.header.frame_id = 'panda_link0'
        req.ik_request.pose_stamped.pose.position.x, req.ik_request.pose_stamped.pose.position.y, req.ik_request.pose_stamped.pose.position.z = map(float, desired)
        req.ik_request.pose_stamped.pose.orientation = wrist.orientation
        req.ik_request.robot_state = start
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 3
        ik = self.call(GetPositionIK, '/compute_ik', req)
        if ik.error_code.val != 1:
            raise RuntimeError(f'No collision-free placement IK: {ik.error_code.val}')
        solution = dict(zip(ik.solution.joint_state.name, ik.solution.joint_state.position))
        goal = MoveGroup.Goal()
        goal.request.group_name = 'panda_arm'
        goal.request.pipeline_id = 'ompl'
        goal.request.planner_id = 'RRTConnectkConfigDefault'
        goal.request.start_state = start
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 30.
        goal.request.max_velocity_scaling_factor = 0.2
        goal.request.max_acceleration_scaling_factor = 0.2
        goal.request.goal_constraints = [Constraints(joint_constraints=[JointConstraint(joint_name=n, position=float(solution[n]), tolerance_above=0.005, tolerance_below=0.005, weight=1.) for n in names])]
        goal.planning_options.plan_only = True
        client = ActionClient(self, MoveGroup, '/move_action')
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError('MoveGroup unavailable')
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle or not handle.accepted:
            raise RuntimeError('Placement planning rejected')
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future)
        result = future.result().result
        if result.error_code.val != 1:
            raise RuntimeError(f'Collision-checked transport failed: {result.error_code.val}')
        trajectory = result.planned_trajectory.joint_trajectory
        if len(trajectory.points) < 2:
            raise RuntimeError('Incomplete transport trajectory')
        return trajectory

    def run(self):
        load_public_scene(self, allow_pickup_support=True)
        names = [f'panda_joint{i}' for i in range(1, 8)]
        deadline = time.monotonic() + 15
        while not all(n in self.joints for n in names) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not all(n in self.joints for n in names):
            raise RuntimeError('Missing measured arm state')
        start = RobotState()
        start.is_diff = True
        start.joint_state = JointState(name=list(self.joints), position=[float(v) for v in self.joints.values()])
        req = GetPositionFK.Request()
        req.header.frame_id = 'panda_link0'
        req.fk_link_names = ['panda_link7']
        req.robot_state = start
        fk = self.call(GetPositionFK, '/compute_fk', req)
        if fk.error_code.val != 1 or not fk.pose_stamped:
            raise RuntimeError('Measured wrist FK failed')
        wrist = fk.pose_stamped[0].pose
        base = np.array([0.3, -0.85, 0.25])
        hand = np.array([wrist.position.x, wrist.position.y, wrist.position.z]) + base
        rotation = Rotation.from_quat([wrist.orientation.x, wrist.orientation.y, wrist.orientation.z, wrist.orientation.w])
        text = subprocess.check_output(['gz', 'topic', '-e', '-t', '/world/library_scene/dynamic_pose/info', '-n', '1'], text=True, timeout=15)
        block = re.search(r'name:\s*"book_017".*?position\s*\{(.*?)\}.*?orientation\s*\{(.*?)\}', text, re.S)
        if not block:
            raise RuntimeError('Independent Gazebo book pose unavailable')
        def vals(raw, fields):
            found = {k:float(v) for k,v in re.findall(r'([xyzw]):\s*([-+0-9.eE]+)', raw)}
            return [found.get(k, 1. if k == 'w' else 0.) for k in fields]
        book = np.array(vals(block[1], 'xyz'))
        book_rotation = Rotation.from_quat(vals(block[2], 'xyzw'))
        if self.get_parameter('retreat').value:
            scene = PlanningScene(is_diff=True)
            scene.robot_state.is_diff = True
            removed = AttachedCollisionObject(link_name='panda_link7')
            removed.object.id = 'book_017'
            removed.object.operation = CollisionObject.REMOVE
            scene.robot_state.attached_collision_objects = [removed]
            obj = CollisionObject(id='book_017',operation=CollisionObject.ADD)
            obj.header.frame_id = 'panda_link0'
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.08,.05,.30])]
            pose = Pose()
            pose.position.x,pose.position.y,pose.position.z = map(float,book-base)
            pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w = map(float,book_rotation.as_quat())
            obj.primitive_poses = [pose]
            scene.world.collision_objects = [obj]
            read = GetPlanningScene.Request()
            read.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            acm = self.call(GetPlanningScene,'/get_planning_scene',read).scene.allowed_collision_matrix
            for link in ('panda_link7','panda_hand','panda_leftfinger','panda_rightfinger'):
                for name in ('book_017',link):
                    if name not in acm.entry_names:
                        for row in acm.entry_values:
                            row.enabled.append(False)
                        acm.entry_names.append(name)
                        acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
                a,b=acm.entry_names.index('book_017'),acm.entry_names.index(link)
                acm.entry_values[a].enabled[b]=acm.entry_values[b].enabled[a]=True
            scene.allowed_collision_matrix = acm
            if not self.call(ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=scene)).success:
                raise RuntimeError('Failed to restore released book world geometry')
            traj = self.plan_segment(hand-base+np.array([0.,-.12,.04]),wrist,start,names)
            times = np.array([p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in traj.points])
            duration = np.ceil(times[-1]/.01)*.01
            times *= duration/times[-1]
            grid = np.arange(0.,duration+.001,.01)
            positions = np.array([[p.positions[traj.joint_names.index(n)] for n in names] for p in traj.points])
            samples = np.column_stack([np.interp(grid,times,positions[:,j]) for j in range(7)])
            velocity = np.gradient(samples,.01,axis=0)
            out = Path(self.get_parameter('output_dir').value)
            with (out/'planned_retreat_trajectory.csv').open('w',newline='') as stream:
                writer=csv.writer(stream)
                writer.writerow(['time_sec',*names,*[f'{n}_velocity_rad_s' for n in names]])
                writer.writerows([[float(t),*map(float,p),*map(float,v)] for t,p,v in zip(grid,samples,velocity)])
            return
        offset = book - hand
        slot = json.loads(Path(self.get_parameter('slot_pose_file').value).read_text())
        target = np.array(slot['position_m'])
        layout = yaml.safe_load((Path(__file__).resolve().parents[2]/'inputs/slot_layout.yaml').read_text())
        target[2] += float(layout['geometry']['release_clearance_m'])
        local_offset = rotation.inv().apply(offset)
        final_wrist_rotation = book_rotation.inv()*rotation
        desired = target-final_wrist_rotation.apply(local_offset)-base
        attached = AttachedCollisionObject()
        attached.link_name = 'panda_link7'
        attached.touch_links = ['panda_link7', 'panda_hand', 'panda_leftfinger', 'panda_rightfinger']
        obj = attached.object
        obj.id = 'book_017'
        obj.header.frame_id = 'panda_link7'
        obj.operation = CollisionObject.ADD
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.08, 0.05, 0.30])]
        relative = Pose()
        relative.position.x, relative.position.y, relative.position.z = map(float, rotation.inv().apply(offset))
        relative.orientation.x, relative.orientation.y, relative.orientation.z, relative.orientation.w = map(float, (rotation.inv()*book_rotation).as_quat())
        obj.primitive_poses = [relative]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        if not self.call(ApplyPlanningScene, '/apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('Attached book collision geometry rejected')
        check = self.call(GetStateValidity,'/check_state_validity',GetStateValidity.Request(robot_state=start,group_name='panda_arm'))
        diagnostics = {'measured_book_position_m':book.tolist(),'measured_wrist_position_m':hand.tolist(),
                       'relative_grasp_position_m':list(map(float,rotation.inv().apply(offset))),
                       'start_state_valid':check.valid,
                       'contacts':[{'body1':c.contact_body_1,'body2':c.contact_body_2,'depth_m':c.depth} for c in check.contacts]}
        (Path(self.get_parameter('output_dir').value)/'transport_start_collision_check.json').write_text(json.dumps(diagnostics,indent=2))
        # Lift clear of the source before lateral transport. Both segments
        # include the attached box and public obstacles in MoveIt's checks.
        lift = hand-base+np.array([0.,0.,.04])
        segments = []
        for index,waypoint in enumerate((lift, desired)):
            if index:
                wrist.orientation.x,wrist.orientation.y,wrist.orientation.z,wrist.orientation.w = map(float,final_wrist_rotation.as_quat())
            traj = self.plan_segment(waypoint,wrist,start,names)
            times = np.array([p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in traj.points])
            positions = np.array([[p.positions[traj.joint_names.index(n)] for n in names] for p in traj.points])
            duration = np.ceil(times[-1]/.01)*.01
            times *= duration/times[-1]
            segment_grid = np.arange(0.,duration+.001,.01)
            segment = np.column_stack([np.interp(segment_grid,times,positions[:,j]) for j in range(7)])
            segments.append(segment if not segments else segment[1:])
            updated = dict(zip(start.joint_state.name,start.joint_state.position))
            updated.update(zip(names,map(float,positions[-1])))
            start = RobotState(is_diff=True,joint_state=JointState(name=list(updated),position=list(updated.values())))
        samples = np.vstack(segments)
        grid = np.arange(len(samples))*.01
        velocity = np.gradient(samples, 0.01, axis=0)
        out = Path(self.get_parameter('output_dir').value)
        out.mkdir(parents=True, exist_ok=True)
        with (out/'planned_place_trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_sec', *names, *[f'{n}_velocity_rad_s' for n in names]])
            writer.writerows([[float(t), *map(float,p), *map(float,v)] for t,p,v in zip(grid,samples,velocity)])
        (out/'place_planning_evidence.json').write_text(json.dumps({'book_pose_at_attach_m':book.tolist(), 'hand_pose_at_attach_m':hand.tolist(), 'attachment_offset_m':offset.tolist(), 'desired_book_pose_m':target.tolist(), 'planning_status':'collision_checked_moveit', 'attached_book_geometry':True}, indent=2))


def main(args=None):
    rclpy.init(args=args)
    node = PlacePlanner()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
