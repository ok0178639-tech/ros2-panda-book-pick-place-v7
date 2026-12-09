"""Read-only, timestamped TF and numeric Gazebo entity evidence."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener


class RuntimeMonitor(Node):
    def __init__(self):
        super().__init__('runtime_state_monitor')
        self.declare_parameter('output_dir','/tmp/robot_task_outputs')
        folder = Path(self.get_parameter('output_dir').value) / 'raw'
        folder.mkdir(parents=True, exist_ok=True)
        self.stream = (folder/'runtime_state_samples.jsonl').open('w', buffering=1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.sim_time = None
        self.create_subscription(Clock,'/clock',self.clock,20)
        self.create_subscription(String,'/panda/gripper/entity_state',self.entity,50)
        self.create_subscription(String,'/panda/physics/contact_frame',self.contacts,100)
        self.create_timer(0.5,self.sample_tf)

    def write(self,kind,data):
        self.stream.write(json.dumps({'kind':kind, 'received_sim_time_sec':self.sim_time, 'data':data})+'\n')

    def clock(self,m):
        self.sim_time = m.clock.sec+m.clock.nanosec/1e9

    def entity(self,m):
        self.write('entity',json.loads(m.data))

    def contacts(self,m):
        self.write('physics_contacts',json.loads(m.data))

    def sample_tf(self):
        for parent,child in [('world','base_link'),('world','panda_link0'),('world','camera_color_optical_frame'),('panda_link0','tool0')]:
            try:
                tf = self.buffer.lookup_transform(parent,child,rclpy.time.Time())
                p,q = tf.transform.translation,tf.transform.rotation
                self.write('tf',{'parent':parent,'child':child,'stamp_sec':tf.header.stamp.sec+tf.header.stamp.nanosec/1e9,'translation_m':[p.x,p.y,p.z],'rotation_xyzw':[q.x,q.y,q.z,q.w]})
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = RuntimeMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
