import csv
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node


class OutputValidator(Node):
    def __init__(self):
        super().__init__('output_validator')
        self.declare_parameter('output_dir', '/tmp/robot_task_outputs')
        output_dir = Path(str(self.get_parameter('output_dir').value))
        required = ['detection_result.json', 'target_pose_world.json', 'planned_trajectory.csv', 'planned_place_trajectory.csv', 'execution_report.json', 'attachment_events.json', 'joint_state_motion_evidence.json', 'collision_audit.json', 'physical_placement_verification.json', 'runtime_evidence.json']
        errors = [f'{name} is missing' for name in required if not (output_dir / name).exists()]
        for name in ('planned_trajectory.csv', 'planned_place_trajectory.csv'):
            path = output_dir / name
            if not path.exists():
                continue
            with path.open(newline='', encoding='utf-8') as handle:
                rows = list(csv.DictReader(handle))
            expected = {'time_sec', *[f'panda_joint{i}' for i in range(1, 8)], *[f'panda_joint{i}_velocity_rad_s' for i in range(1, 8)]}
            if not rows or not expected.issubset(rows[0]):
                errors.append(f'{name} schema is incomplete')
            else:
                times = [float(row['time_sec']) for row in rows]
                if any(not math.isfinite(float(value)) for row in rows for value in row.values()):
                    errors.append(f'{name} contains non-finite values')
                if abs(times[0]) > 1e-9 or any(abs((b - a) - 0.01) > 1e-6 for a, b in zip(times, times[1:])):
                    errors.append(f'{name} sampling is not 0.01 seconds from zero')
        if (output_dir / 'detection_result.json').exists():
            detection = json.loads((output_dir / 'detection_result.json').read_text(encoding='utf-8'))
            if detection.get('book_id') != 'book_017' or detection.get('detection_status') != 'detected':
                errors.append('target detection is not independently valid')
        if (output_dir / 'execution_report.json').exists():
            report = json.loads((output_dir / 'execution_report.json').read_text(encoding='utf-8'))
            if report.get('execution_status') != 'succeeded' or report.get('action_status_code')!=4 or report.get('action_result_error_code')!=0:
                errors.append('trajectory action did not succeed')
        if (output_dir / 'attachment_events.json').exists():
            events = json.loads((output_dir / 'attachment_events.json').read_text(encoding='utf-8'))
            names = [event.get('event') for event in events.get('events', [])]
            fixed_joint = any(any(token in str(event.get('attachment_type', '')).lower() for token in ('fixed_joint', 'detachable_joint')) for event in events.get('events', []))
            if events.get('book_entity') != 'book_017' or 'attach' not in names or 'detach' not in names or not fixed_joint:
                errors.append('attachment identity or attach/detach evidence is incomplete')
        if (output_dir / 'collision_audit.json').exists():
            audit = json.loads((output_dir / 'collision_audit.json').read_text(encoding='utf-8'))
            if (audit.get('passed') is not True or audit.get('contact_evidence_complete') is not True
                    or audit.get('simulation_clock_observed') is not True
                    or audit.get('fresh_contact_sample_count', 0) < 3):
                errors.append('collision evidence is missing or invalid')
        if errors:
            self.get_logger().error('Output validation failed: ' + '; '.join(errors))
            raise RuntimeError('Output validation failed')
        from robot_book_task.evidence_checks import check_evidence
        check_evidence(output_dir)
        self.get_logger().info('Output validation passed')


def main(args=None):
    rclpy.init(args=args)
    node = OutputValidator()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
