import json, os, threading, time
import rclpy
from rclpy.node import Node
import paho.mqtt.client as mqtt
from .iodd import IODD

class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_iodd_node')
        self.declare_parameter('iodd_path', '/app/config/TwoGrip-TG200-IODD1.1.xml')
        self.declare_parameter('mqtt_host', '127.0.0.1')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('travel_seconds', 0.8)
        self.iodd = IODD(self.get_parameter('iodd_path').value)
        self.lock = threading.RLock()
        self.state = 'open'
        self.part_present = False
        self.gripping_force = self.iodd.parameters['Gripping Force (%)'].default or 50
        self.cycle_counter = 0
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id='tg200-iodd-bridge')
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        host, port = self.get_parameter('mqtt_host').value, self.get_parameter('mqtt_port').value
        self.client.connect(host, int(port), 60)
        self.client.loop_start()
        self.create_timer(0.1, self.publish_status)
        self.get_logger().info('IODD loaded: %s' % ', '.join(self.iodd.parameters))

    def on_connect(self, client, userdata, flags, rc):
        for topic in ('tg200/commands/process_data_out', 'tg200/parameters/write', 'tg200/sim/part_present'):
            client.subscribe(topic)
        self.get_logger().info('MQTT connected; subscribed to TG-200 command topics')

    def on_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload.decode())
            with self.lock:
                if msg.topic == 'tg200/sim/part_present':
                    self.part_present = bool(data.get('present', False))
                elif msg.topic == 'tg200/parameters/write':
                    name, value = data['name'], data['value']
                    p = self.iodd.validate_write(name, value)
                    if name == 'Gripping Force (%)':
                        self.gripping_force = value
                    client.publish('tg200/parameters/ack', json.dumps({
                        'ok': True,
                        'name': name,
                        'index': p.index,
                        'value': value
                    }))

                elif msg.topic == 'tg200/commands/process_data_out':
                    decoded = self.iodd.decode_bits(
                        data.get('raw', 0), self.iodd.outputs
                    )
                    # Also accept named command fields, encoded according to the IODD map.
                    decoded.update({k: bool(data[k]) for k in ('Command: Close Gripper', 'Command: Open Gripper') if k in data})
                    close = decoded.get('Command: Close Gripper', False)
                    open_ = decoded.get('Command: Open Gripper', False)
                    try:
                        action = self.iodd.validate_commands(close, open_)
                    except ValueError as exc:
                        client.publish('tg200/commands/ack', json.dumps({'accepted': False, 'reason': str(exc)}))
                        return
                    if action: threading.Thread(target=self._move, args=(action,), daemon=True).start()
        except Exception as exc:
            self.get_logger().error(f'MQTT request rejected: {exc}')
            client.publish('tg200/errors', json.dumps({'error': str(exc)}))

    def _move(self, target):
        with self.lock:
            if self.state == 'moving': return
            self.state = 'moving'
        time.sleep(float(self.get_parameter('travel_seconds').value))
        with self.lock:
            self.state = target
            if target == 'closed': self.cycle_counter += 1
        self.client.publish('tg200/commands/ack', json.dumps({'accepted': True, 'state': target}))

    def publish_status(self):
        with self.lock:
            closed = self.state == 'closed'
            opened = self.state == 'open'

            values = {
                'Part Gripped': bool(closed and self.part_present),
                'Gripper Fully Open': opened,
                'Gripper Fully Closed': closed
            }

            raw = self.iodd.encode_bits(values, self.iodd.inputs)

            payload = {
                'raw': raw,
                'bits': self.iodd.decode_bits(raw, self.iodd.inputs),
                'state': self.state,
                'parameters': {
                    'Gripping Force (%)': self.gripping_force,
                    'Total Grip Cycles': self.cycle_counter
                }
            }

        self.client.publish(
            'tg200/status/process_data_in',
            json.dumps(payload),
            retain=True
        )

        for name, p in self.iodd.parameters.items():
            if name == 'Gripping Force (%)':
                value = self.gripping_force
            elif name == 'Total Grip Cycles':
                value = self.cycle_counter
            else:
                value = p.default

            parameter_data = {
                'index': p.index,
                'name': name,
                'value': value,
                'access': p.access
            }

            message = json.dumps(parameter_data)

            self.client.publish(
                f'tg200/parameters/read/{p.index}',
                message,
                retain=True
            )

            self.client.publish(
                'tg200/parameters/read',
                message
            )
    def destroy_node(self):
        self.client.loop_stop(); self.client.disconnect()
        super().destroy_node()

def main():
    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as exc:
        if 'context is not valid' not in str(exc):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()


