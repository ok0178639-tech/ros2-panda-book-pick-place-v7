"""Record numeric native-joint transitions without controlling the world."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RuntimeAttachmentDriver(Node):
    def __init__(self):
        super().__init__('runtime_attachment_driver')
        self.declare_parameter('output_dir','/tmp/robot_task_outputs')
        self.output = Path(self.get_parameter('output_dir').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.events = []
        self.ids = set()
        self.missing = False
        self.attached = False
        self.last_sample = -1.
        self.create_subscription(String,'/panda/gripper/entity_state',self.state,100)

    def state(self,msg):
        s = json.loads(msg.data)
        self.ids.add((s['book_model_id'],s['book_link_id']))
        self.missing |= not s['book_entity_exists']
        active = s['joint_component_present']
        transition = active != self.attached
        if transition or (active and s['simulation_time_sec']-self.last_sample >= .1):
            event = dict(s)
            event.update(event=('attach' if active else 'detach') if transition else 'attached_follow_sample',
                         book_entity='book_017',book_pose_m=s['book_position_m'],
                         attachment_type='gazebo_native_detachable_joint',source='ECM_numeric_component_observation')
            self.events.append(event)
            self.last_sample = s['simulation_time_sec']
            self.write()
        self.attached = active

    def write(self):
        path = self.output/'attachment_events.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps({'attachment_mode':'gazebo_native_detachable_joint',
            'book_entity':'book_017','entity_identity_preserved':len(self.ids)==1 and not self.missing,
            'numeric_entity_ids':[list(i) for i in self.ids], 'events':self.events},indent=2))
        temporary.replace(path)


def main(args=None):
    rclpy.init(args=args)
    node = RuntimeAttachmentDriver()
    try:
        rclpy.spin(node)
    finally:
        node.write()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
