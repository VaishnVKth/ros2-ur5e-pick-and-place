import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Float32, Bool
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class VisionPublisher(Node):
    def __init__(self):
        super().__init__('vision_publisher_node')
        self.pose_pub = self.create_publisher(PoseStamped, '/vision/object_pose', 10)
        self.conf_pub = self.create_publisher(Float32, '/vision/confidence', 10)
        self.valid_pub = self.create_publisher(Bool, '/vision/valid', 10)
        self.tf_pub = StaticTransformBroadcaster(self)
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'; t.child_frame_id = 'camera_link'
        t.transform.translation.x = 0.45; t.transform.translation.y = 0.0; t.transform.translation.z = 0.65
        t.transform.rotation.w = 1.0
        self.tf_pub.sendTransform(t)
        self.n = 0
        self.create_timer(2.0, self.publish_detection)

    def publish_detection(self):
        self.n += 1
        p = PoseStamped(); p.header.stamp = self.get_clock().now().to_msg(); p.header.frame_id = 'camera_link'
        # Camera-frame candidate; the orchestrator resolves camera_link -> base_link via TF.
        p.pose.position.x = 0.15 + 0.03 * math.sin(self.n * 0.3)
        p.pose.position.y = 0.10; p.pose.position.z = -0.35
        p.pose.orientation.w = 1.0
        self.pose_pub.publish(p)
        self.conf_pub.publish(Float32(data=0.96 if self.n % 5 else 0.25))
        self.valid_pub.publish(Bool(data=True))

def main():
    rclpy.init()
    node = VisionPublisher()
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