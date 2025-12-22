#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from rclpy.qos import qos_profile_sensor_data

class TfToPoseStable(Node):
    def __init__(self):
        super().__init__('tf_to_pose_stable')

        self.declare_parameter('parent_frame', 'map')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('out_topic', '/vehicle_pose')
        self.declare_parameter('rate_hz', 30.0)

        self.parent = str(self.get_parameter('parent_frame').value)
        self.child  = str(self.get_parameter('child_frame').value)
        self.out_topic = str(self.get_parameter('out_topic').value)
        rate_hz = float(self.get_parameter('rate_hz').value)

        self.pub = self.create_publisher(PoseStamped, self.out_topic, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(1.0 / max(rate_hz, 1.0), self.on_timer)
        self._warn_count = 0

        self.get_logger().info(f'Publishing {self.out_topic} from TF: {self.parent} -> {self.child} @ {rate_hz} Hz')

    def on_timer(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.parent, self.child, rclpy.time.Time())
        except Exception as e:
            # 不要崩：只做节流 warn
            self._warn_count += 1
            if self._warn_count % 30 == 1:
                self.get_logger().warn(f'Waiting TF {self.parent}->{self.child}: {e}')
            return

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.parent
        msg.pose.position.x = tf.transform.translation.x
        msg.pose.position.y = tf.transform.translation.y
        msg.pose.position.z = tf.transform.translation.z
        msg.pose.orientation = tf.transform.rotation
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = TfToPoseStable()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

