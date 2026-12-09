import json
import math
import re
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
import yaml
import hashlib


class PhysicalPlacementVerifier(Node):
    """Read-only verifier for an already executed Gazebo attachment sequence."""

    def __init__(self):
        super().__init__('physical_placement_verifier')
        self.declare_parameter('world', 'library_scene')
        self.declare_parameter('entity', 'book_017')
        self.declare_parameter('requirements_file', '')
        self.declare_parameter('slot_layout_file', '')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')

    def target_from_public_geometry(self):
        requirements = yaml.safe_load(Path(str(self.get_parameter('requirements_file').value)).read_text())
        layout = yaml.safe_load(Path(str(self.get_parameter('slot_layout_file').value)).read_text())
        row, column = [int(v) for v in re.fullmatch(
            r'shelf_slot_(\d{2})_(\d{2})', requirements['target_slot_id']).groups()]
        geometry = layout['geometry']
        width = (geometry['shelf_inner_x_max_m'] - geometry['shelf_inner_x_min_m']) / layout['numbering']['column_count']
        x = geometry['shelf_inner_x_min_m'] + (column - 0.5) * width
        y = (geometry['shelf_back_y_m']
             - layout['book_clearance']['book_half_depth_m']
             - layout['book_clearance']['minimum_back_clearance_m'])
        z = geometry['shelf_surface_z_m'][row - 1] + 0.15 + geometry['slot_clearance_m']
        return requirements, [x, y, z]

    def read_pose(self):
        world = str(self.get_parameter('world').value)
        entity = str(self.get_parameter('entity').value)
        command = ['gz', 'topic', '-e', '-t', f'/world/{world}/dynamic_pose/info', '-n', '1']
        text = subprocess.run(command, check=True, text=True, capture_output=True, timeout=20).stdout
        # Pose messages contain nested position/orientation blocks, so do not
        # stop at the first closing brace after the entity name.
        match = re.search(
            rf'pose\s*\{{\s*name:\s*"{re.escape(entity)}"(?P<body>.*?)(?=\n\s*pose\s*\{{|\Z)',
            text,
            re.S,
        )
        if not match:
            raise RuntimeError(f'Gazebo dynamic pose stream did not contain {entity}')
        block = match.group('body')
        position = re.search(r'position\s*\{(.*?)\}', block, re.S)
        if not position:
            raise RuntimeError('Gazebo pose has no position block')
        values = {key: float(value) for key, value in re.findall(
            r'\b([xyz]):\s*([-+0-9.eE]+)', position.group(1))}
        if not {'x', 'y', 'z'} <= values.keys():
            raise RuntimeError('Gazebo pose is missing one or more coordinates')
        rotation = re.search(r'orientation\s*\{(.*?)\}', block, re.S)
        identity = re.search(r'\bid:\s*(\d+)', block)
        stamp = re.search(r'stamp\s*\{(.*?)\}', text, re.S)
        if not rotation or not identity or not stamp:
            raise RuntimeError('Independent pose must contain orientation, entity ID and simulation time')
        q = {k:float(v) for k,v in re.findall(r'\b([xyzw]):\s*([-+0-9.eE]+)', rotation[1])}
        clock = {k:int(v) for k,v in re.findall(r'\b(sec|nsec):\s*(\d+)', stamp[1])}
        self.last_state = {'entity_id':int(identity[1]), 'simulation_time_sec':clock.get('sec',0)+clock.get('nsec',0)/1e9,
            'position_m':[values[k] for k in 'xyz'], 'orientation_xyzw':[q.get(k, 1. if k=='w' else 0.) for k in 'xyzw']}
        folder = Path(str(self.get_parameter('output_dir').value))/'raw'
        folder.mkdir(parents=True,exist_ok=True)
        with (folder/'gazebo_model_pose_readbacks.jsonl').open('a') as stream:
            stream.write(json.dumps({'topic':f'/world/{world}/dynamic_pose/info','raw_gazebo_message':text,'parsed':self.last_state})+'\n')
        return [values['x'], values['y'], values['z']]

    def initial_pose_from_scene(self):
        scene = Path(str(self.get_parameter('scene_file').value)).read_text(encoding='utf-8')
        block = re.search(r'<model\s+name="book_017".*?</model>', scene, re.S)
        if not block:
            raise RuntimeError('Public scene does not contain book_017')
        pose = re.search(r'<pose>\s*([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)', block.group(0))
        if not pose:
            raise RuntimeError('Public scene has no initial book pose')
        return [float(v) for v in pose.groups()]

    def run(self):
        requirements, target = self.target_from_public_geometry()
        output_dir = Path(str(self.get_parameter('output_dir').value))
        execution_report_file = output_dir / 'execution_report.json'
        attachment_evidence_file = output_dir / 'attachment_events.json'
        collision_audit_file = output_dir / 'collision_audit.json'
        if not execution_report_file.exists():
            raise RuntimeError('Missing execution_report.json; final pose alone is not execution evidence')
        execution_report = json.loads(execution_report_file.read_text(encoding='utf-8'))
        if (execution_report.get('execution_status') != 'succeeded' or
                execution_report.get('action_status_code') != 4 or
                execution_report.get('action_result_error_code') != 0):
            raise RuntimeError('A successful FollowJointTrajectory result is required')
        phases = execution_report.get('phases', [])
        if not {'pickup','place'} <= {p.get('phase') for p in phases} or any(
                p.get('execution_status') != 'succeeded' or p.get('action_status_code') != 4 or
                p.get('action_result_error_code') != 0 or not p.get('feedback') for p in phases):
            raise RuntimeError('Both successful actions and raw action feedback are required')
        if not attachment_evidence_file.exists():
            raise RuntimeError('Missing attachment_events.json')
        attachment_evidence = json.loads(attachment_evidence_file.read_text(encoding='utf-8'))
        event_names = [event.get('event') for event in attachment_evidence.get('events', [])]
        if 'attach' not in event_names or 'detach' not in event_names:
            raise RuntimeError('Attachment evidence must contain attach and detach events')
        if not attachment_evidence.get('entity_identity_preserved'):
            raise RuntimeError('Book entity identity was not preserved through attachment')
        fixed_joint = any(
            any(token in str(event.get('attachment_type', '')).lower() for token in ('fixed_joint', 'detachable_joint'))
            for event in attachment_evidence.get('events', [])
        )
        if not fixed_joint:
            raise RuntimeError('Gazebo fixed-joint attachment evidence is missing')
        if not collision_audit_file.exists():
            raise RuntimeError('Missing collision_audit.json from the motion interval')
        collision_audit = json.loads(collision_audit_file.read_text(encoding='utf-8'))
        if not collision_audit.get('samples'):
            raise RuntimeError('No actual physics-step collision observations')
        raw_file = output_dir / 'raw' / 'runtime_state_samples.jsonl'
        raw = [json.loads(line) for line in raw_file.read_text().splitlines()]
        entities = [r['data'] for r in raw if r['kind'] == 'entity']
        transforms = [r['data'] for r in raw if r['kind'] == 'tf']
        if len(entities) < 20 or any(not e['book_entity_exists'] for e in entities):
            raise RuntimeError('Missing or interrupted numeric entity evidence')
        model_ids = {e['book_model_id'] for e in entities}
        link_ids = {e['book_link_id'] for e in entities}
        attached = [e for e in entities if e['joint_component_present']]
        if len(model_ids) != 1 or len(link_ids) != 1 or not attached:
            raise RuntimeError('Book identity or native joint evidence is invalid')
        released = [e for e in entities if not e['joint_component_present'] and e['simulation_time_sec'] > attached[-1]['simulation_time_sec']]
        if len(released) < 2:
            raise RuntimeError('Native joint removal was not independently observed')
        required_tf = {('world','base_link'),('world','panda_link0'),('world','camera_color_optical_frame'),('panda_link0','tool0')}
        if not required_tf <= {(t['parent'],t['child']) for t in transforms}:
            raise RuntimeError('Actual required TF lookups are incomplete')
        measured = self.read_pose()
        stable_states = [dict(self.last_state)]
        deadline = time.monotonic() + 90.
        while stable_states[-1]['simulation_time_sec'] - stable_states[0]['simulation_time_sec'] < 2.0:
            if time.monotonic() >= deadline:
                raise RuntimeError('Post-release simulation-time stability window timed out')
            time.sleep(0.3)
            self.read_pose()
            if self.last_state['simulation_time_sec'] <= stable_states[-1]['simulation_time_sec']:
                raise RuntimeError('Non-increasing independent pose timestamps')
            stable_states.append(dict(self.last_state))
        stable_measurement = stable_states[-1]['position_m']
        if len({s['entity_id'] for s in stable_states}) != 1:
            raise RuntimeError('Entity ID changed during stability readback')
        if stable_states[-1]['entity_id'] not in model_ids:
            raise RuntimeError('Final independent readback refers to a different entity')
        def orientation_error(state):
            q = state['orientation_xyzw']
            norm = math.sqrt(sum(v*v for v in q))
            if not norm:
                raise RuntimeError('Invalid measured quaternion')
            return math.degrees(2*math.acos(min(1.,abs(q[3])/norm)))
        angle = max(orientation_error(s) for s in stable_states)
        if angle > float(requirements['orientation_tolerance_deg']):
            raise RuntimeError(f'Final orientation error {angle:.6f} deg exceeds tolerance')
        stability_drift = max(math.dist(measured,s['position_m']) for s in stable_states)
        if stability_drift > 0.01:
            raise RuntimeError(f'Post-release pose is not stable: drift {stability_drift:.6f} m')
        initial = self.initial_pose_from_scene()
        displacement = math.sqrt(sum((a - b) ** 2 for a, b in zip(measured, initial)))
        if displacement < 0.05:
            raise RuntimeError('Book did not show an independently measurable displacement')
        error = max(math.dist(s['position_m'],target) for s in stable_states)
        tolerance = float(requirements['position_tolerance_m'])
        result = {
            'book_id': requirements['target_book_id'],
            'slot_id': requirements['target_slot_id'],
            'world': str(self.get_parameter('world').value),
            'target_position_m': target,
            'measured_position_m': measured,
            'stable_position_m': stable_measurement,
            'post_release_stability_drift_m': stability_drift,
            'post_release_stability_window_sec': stable_states[-1]['simulation_time_sec']-stable_states[0]['simulation_time_sec'],
            'post_release_state_samples': stable_states,
            'orientation_error_deg': angle,
            'orientation_tolerance_deg': float(requirements['orientation_tolerance_deg']),
            'book_model_entity_id':stable_states[-1]['entity_id'],
            'initial_position_m': initial,
            'displacement_from_public_initial_pose_m': displacement,
            'position_error_m': error,
            'tolerance_m': tolerance,
            'independent_gazebo_pose_check': error <= tolerance,
            'execution_status': 'verified_from_runtime_gazebo_state' if error <= tolerance else 'placement_verification_failed',
            'action_execution_verified': True,
            'attachment_identity_verified': fixed_joint and attachment_evidence.get('entity_identity_preserved') is True,
            'release_state_readback_verified': True,
        }
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'physical_placement_verification.json').write_text(
            json.dumps(result, indent=2), encoding='utf-8')
        time.sleep(1.)
        from robot_book_task.evidence_checks import check_evidence
        metrics = check_evidence(output_dir)
        (output_dir/'independent_evidence_checks.json').write_text(json.dumps(metrics,indent=2))
        collision_audit = json.loads(collision_audit_file.read_text())
        (output_dir / 'runtime_evidence.json').write_text(json.dumps({
            'tf_lookup': {'actual_samples':transforms,'required_pairs':sorted(required_tf)},
            'numeric_entity_model_ids':sorted(model_ids),
            'numeric_entity_link_ids':sorted(link_ids),
            'native_joint_attached_sample_count':len(attached),
            'native_joint_removed_sample_count':len(released),
            'raw_runtime_file':'raw/runtime_state_samples.jsonl',
            'raw_runtime_sha256':hashlib.sha256(raw_file.read_bytes()).hexdigest(),
            'gazebo_model_state_readback': True,
            'world': str(self.get_parameter('world').value),
            'entity': str(self.get_parameter('entity').value),
            'measured_position_m': measured,
            'independent_readback': True,
            'entity_identity_preserved': True,
            'attachment_evidence': attachment_evidence,
            'along_path_collision_audit': collision_audit,
        }, indent=2), encoding='utf-8')
        if error > tolerance:
            raise RuntimeError(f'Final Gazebo position error {error:.6f} exceeds {tolerance:.6f}')
        self.get_logger().info('Gazebo final model state passed independent verification')


def main(args=None):
    rclpy.init(args=args)
    node = PhysicalPlacementVerifier()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
