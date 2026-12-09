"""Audit read-only Gazebo physics-step contact frames; no cached contacts."""
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CollisionAudit(Node):
    def __init__(self):
        super().__init__('collision_audit')
        self.declare_parameter('duration_sec', 1800.)
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        self.output = Path(self.get_parameter('output_dir').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.frames = []
        self.entity_samples = []
        self.create_subscription(String, '/panda/physics/contact_frame', self.contacts, 200)
        self.create_subscription(String, '/panda/gripper/entity_state', self.entity, 100)
        self.create_timer(1., self.write)

    def contacts(self, msg):
        frame = json.loads(msg.data)
        if self.frames and frame['last_iteration'] <= self.frames[-1]['last_iteration']:
            return
        self.frames.append(frame)

    def entity(self, msg):
        self.entity_samples.append(json.loads(msg.data))

    @staticmethod
    def forbidden(event, lift_time=float('inf')):
        a, b = event['pair']
        book = 'book_017::' in a or 'book_017::' in b
        robot = 'panda::' in a or 'panda::' in b
        fixed = any(t in a or t in b for t in ('bookshelf::', 'ground_plane::', 'book_pickup_fixture::', 'robot_pedestal::'))
        if robot and fixed:
            return not ('panda::panda_link0::' in a+b and 'robot_pedestal::' in a+b)
        if book and fixed:
            if 'book_pickup_fixture::' in a+b and event['last_sim_time_sec'] < lift_time:
                return False
            return event['book_joint_present']
        if robot and book:
            return not any(t in a+b for t in ('panda::panda_link7::', 'panda::panda_leftfinger::', 'panda::panda_rightfinger::'))
        return False

    def write(self):
        if not self.frames:
            return
        attached = [s for s in self.entity_samples if s['joint_component_present']]
        released = [s for s in self.entity_samples if attached and not s['joint_component_present'] and s['simulation_time_sec'] > attached[-1]['simulation_time_sec']]
        executions = []
        for phase in ('pickup', 'place'):
            path = self.output / f'joint_state_motion_{phase}.json'
            if path.exists():
                executions.extend(json.loads(path.read_text())['samples'])
        start = min((s['stamp_sec'] for s in executions), default=None)
        end = self.frames[-1]['last_sim_time_sec']
        relevant = [f for f in self.frames if start is not None and f['last_sim_time_sec'] >= start]
        gaps = [dict(previous_end=a['last_iteration'], next_start=b['first_iteration'])
                for a,b in zip(relevant,relevant[1:]) if b['first_iteration'] != a['last_iteration']+1]
        expected_links = {f'panda_link{i}' for i in range(8)} | {'panda_leftfinger','panda_rightfinger','link'}
        invalid = []
        for f in relevant:
            links = {c['name'].split('::')[-2] for c in f['inventory']}
            if not expected_links <= links or any(c['observed_physics_steps'] != f['physics_step_count'] for c in f['inventory']):
                invalid.append(f['last_iteration'])
        lift_time = min((s['simulation_time_sec'] for s in attached if
                         math.dist(s['book_position_m'],attached[0]['book_position_m']) > .003),default=float('inf'))
        violations = [e for f in relevant for e in f['events'] if self.forbidden(e,lift_time)]
        covered = bool(relevant and start is not None and relevant[0]['first_sim_time_sec'] <= start and not gaps and not invalid)
        settled = bool(released and end-released[0]['simulation_time_sec'] >= 2.)
        complete = covered and settled and bool(attached)
        report = {
            'contacts_topic':'/panda/physics/contact_frame',
            'source':'read-only Gazebo PostUpdate ContactSensorData for every Panda and book collision at every unpaused physics step',
            'sample_count':len(relevant), 'fresh_contact_sample_count':len(relevant),
            'simulation_clock_observed':True,
            'coverage_start_sim_time_sec':relevant[0]['first_sim_time_sec'] if relevant else None,
            'coverage_end_sim_time_sec':end,
            'motion_start_sim_time_sec':start,
            'post_release_covered_sim_seconds':end-released[0]['simulation_time_sec'] if released else None,
            'book_lift_sim_time_sec':lift_time if lift_time != float('inf') else None,
            'iteration_gaps':gaps, 'incomplete_component_iterations':invalid,
            'robot_contact_evidence_complete':complete, 'contact_evidence_complete':complete,
            'latched_forbidden_contacts':violations,
            'samples':relevant,
            'passed':complete and not violations,
            'policy':'base/pedestal and book support before attachment or after release permitted; arm/environment and attached book/environment contacts forbidden; missing physics steps/components fail evidence',
        }
        path = self.output/'collision_audit.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(report, indent=2))
        temporary.replace(path)
        if time.monotonic()-self.started > float(self.get_parameter('duration_sec').value):
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = CollisionAudit()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
