#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

class OdomToPose(Node):
    def __init__(self):
        super().__init__('filtered_odom_to_pose')
        self.declare_parameter('in_topic', '/odometry/filtered')
        self.declare_parameter('out_topic', '/vehicle_pose_fused')

        self.pub = self.create_publisher(PoseStamped, self.get_parameter('out_topic').value, 20)
        self.sub = self.create_subscription(Odometry, self.get_parameter('in_topic').value, self.cb, 20)

    def cb(self, msg: Odometry):
        out = PoseStamped()
        out.header = msg.header
        out.pose = msg.pose.pose
        self.pub.publish(out)

def main():
    rclpy.init()
    rclpy.spin(OdomToPose())
    rclpy.shutdown()

if __name__ == '__main__':
    main()

