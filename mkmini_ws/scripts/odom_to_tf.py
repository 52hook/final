#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class OdomToTF(Node):
    def __init__(self):
        super().__init__('odom_to_tf')

        self.declare_parameter('in_topic', '/odometry/filtered')
        self.declare_parameter('parent_frame', 'map')
        self.declare_parameter('child_frame', 'body_fused')
        self.declare_parameter('use_now_stamp', True)

        self.in_topic = self.get_parameter('in_topic').value
        self.parent_frame = self.get_parameter('parent_frame').value
        self.child_frame = self.get_parameter('child_frame').value
        self.use_now_stamp = bool(self.get_parameter('use_now_stamp').value)

        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(Odometry, self.in_topic, self.cb, 50)

        self.get_logger().info(
            f"Broadcast TF from {self.in_topic}: {self.parent_frame} -> {self.child_frame} "
            f"(use_now_stamp={self.use_now_stamp})"
        )

    def cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg() if self.use_now_stamp else msg.header.stamp

        t.header.frame_id = self.parent_frame if self.parent_frame else (msg.header.frame_id or 'map')
        t.child_frame_id = self.child_frame if self.child_frame else (msg.child_frame_id or 'base_link')

        p = msg.pose.pose.position
        t.transform.translation.x = float(p.x)
        t.transform.translation.y = float(p.y)
        t.transform.translation.z = float(p.z)

        q = msg.pose.pose.orientation
        t.transform.rotation.x = float(q.x)
        t.transform.rotation.y = float(q.y)
        t.transform.rotation.z = float(q.z)
        t.transform.rotation.w = float(q.w)

        self.br.sendTransform(t)

def main():
    rclpy.init()
    node = OdomToTF()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
