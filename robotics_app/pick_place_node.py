import json, time, threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Bool, String
from tf2_ros import Buffer, TransformListener
import paho.mqtt.client as mqtt

class PickPlaceNode(Node):
    def __init__(self):
        super().__init__('pick_place_node')
        self.declare_parameter('confidence_threshold', 0.70)
        self.declare_parameter('max_reach', 1.15)
        self.declare_parameter('miss_first_grasp', False)
        self.declare_parameter('mqtt_host', '127.0.0.1')
        self.pose = None; self.confidence = 0.0; self.valid = False; self.busy = False
        self.tf_buffer = Buffer(); self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, '/vision/object_pose', self.pose_cb, 10)
        self.create_subscription(Float32, '/vision/confidence', lambda m: setattr(self, 'confidence', m.data), 10)
        self.create_subscription(Bool, '/vision/valid', lambda m: setattr(self, 'valid', m.data), 10)
        self.joints_pub = self.create_publisher(JointState, '/ur5e/joint_states', 10)
        self.state_pub = self.create_publisher(String, '/pick_place/state', 10)
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id='pick-place-orchestrator')
        self.client.connect(self.get_parameter('mqtt_host').value, 1883, 60); self.client.loop_start()
        self.timer = self.create_timer(0.5, self.try_cycle)      
        self.get_logger().info('UR5e pick-and-place orchestrator ready')

    def pose_cb(self, msg): self.pose = msg

    def state(self, name):
        self.state_pub.publish(String(data=name)); self.get_logger().info(name)

    def publish_gripper(self, close=False, open_=False):
        # Command bits are looked up dynamically by the IODD bridge; payload contains semantic names.
        self.client.publish('tg200/commands/process_data_out', json.dumps({'Command: Close Gripper': close, 'Command: Open Gripper': open_}))

    def wait_for_status(self, predicate, timeout=3.0):
        result = {'ok': False}; event = threading.Event()
        def cb(client, userdata, msg):
            try:
                data = json.loads(msg.payload.decode())
                if predicate(data): result['ok'] = True; event.set()
            except Exception: pass
        self.client.message_callback_add('tg200/status/process_data_in', cb)
        self.client.subscribe('tg200/status/process_data_in')
        event.wait(timeout)
        self.client.message_callback_remove('tg200/status/process_data_in')
        return result['ok']

    def move_joints(self, label, seconds=0.5):
        # Lightweight UR5e joint-state simulator: publishes interpolated joint states.
        names = ['shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint']
        targets = {'Home':[0,-1.57,1.57,-1.57,-1.57,0], 'Pre-Grasp':[0.25,-1.25,1.35,-1.65,-1.57,0.2],
                   'Grasp':[0.25,-1.10,1.20,-1.67,-1.57,0.2], 'Lift':[0.25,-1.35,1.45,-1.67,-1.57,0.2],
                   'Place':[-0.5,-1.25,1.35,-1.65,-1.57,-0.2], 'Retreat':[0,-1.57,1.57,-1.57,-1.57,0]}
        target = targets[label]
        start = getattr(self, '_joint_position', targets['Home'])
        steps = 10
        for step in range(1, steps + 1):
            ratio = step / steps
            msg = JointState(); msg.header.stamp = self.get_clock().now().to_msg(); msg.name = names
            msg.position = [a + (b - a) * ratio for a, b in zip(start, target)]
            self.joints_pub.publish(msg); time.sleep(seconds / steps)
        self._joint_position = target

    def try_cycle(self):
        if self.busy or self.pose is None: return
        if not self.valid or self.confidence < float(self.get_parameter('confidence_threshold').value): return
        self.busy = True
        try:
            try:
                tf = self.tf_buffer.lookup_transform('base_link', self.pose.header.frame_id, rclpy.time.Time())
                x = self.pose.pose.position.x + tf.transform.translation.x
                y = self.pose.pose.position.y + tf.transform.translation.y
                z = self.pose.pose.position.z + tf.transform.translation.z
            except Exception as exc:
                self.get_logger().warning(f'TF unavailable; skipping candidate: {exc}'); return
            reach = (x*x + y*y + z*z) ** 0.5
            if reach > float(self.get_parameter('max_reach').value):
                self.get_logger().warning(f'Detection out of reach ({reach:.2f} m)'); return
            for attempt in range(2):
                self.state('Home'); self.move_joints('Home')
                self.state('Pre-Grasp'); self.move_joints('Pre-Grasp')
                force_miss = bool(self.get_parameter('miss_first_grasp').value) and attempt == 0
                self.client.publish('tg200/sim/part_present', json.dumps({'present': not force_miss}))
                self.state('Grasp'); self.move_joints('Grasp')
                self.state('Close'); self.publish_gripper(close=True)
                ok = self.wait_for_status(lambda d: d.get('bits', {}).get('Gripper Fully Closed', False), 3.0)
                if not ok: self.get_logger().error('Gripper close timeout'); self.publish_gripper(open_=True); continue
                status = {'part': False}; ev = threading.Event()
                def verify(client, userdata, msg):
                    try:
                        d=json.loads(msg.payload.decode()); status['part']=d.get('bits',{}).get('Part Gripped',False)
                        if status['part']: ev.set()
                    except Exception: pass
                self.client.message_callback_add('tg200/status/process_data_in', verify)
                ev.wait(1.0); self.client.message_callback_remove('tg200/status/process_data_in')
                if not status['part']:
                    self.get_logger().warning(f'Missed grasp on attempt {attempt+1}; aborting lift and reopening')
                    self.state('Missed grasp - reopen and retry'); self.publish_gripper(open_=True)
                    self.wait_for_status(lambda d: d.get('bits', {}).get('Gripper Fully Open', False), 3.0)
                    continue
                self.state('Lift'); self.move_joints('Lift')
                self.state('Place'); self.move_joints('Place')
                self.state('Open'); self.publish_gripper(open_=True)
                self.wait_for_status(lambda d: d.get('bits', {}).get('Gripper Fully Open', False), 3.0)
                self.client.publish('tg200/sim/part_present', json.dumps({'present': False}))
                self.state('Retreat'); self.move_joints('Retreat')
                self.state('Cycle complete'); break
            self.timer.cancel()
            rclpy.try_shutdown()
        finally:
            self.busy = False

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main():
    rclpy.init()
    node = PickPlaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
