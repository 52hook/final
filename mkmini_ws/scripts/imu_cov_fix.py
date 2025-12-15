#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class ImuCovFix(Node):
    def __init__(self):
        super().__init__('imu_cov_fix')
        self.declare_parameter('in_topic', '/livox/imu')
        self.declare_parameter('out_topic', '/imu/data')

        # 想“更信 IMU”：把这些 std 设小一点
        # yaw 一般更不可靠，所以可以比 roll/pitch 略大
        self.declare_parameter('ori_std_rp', 0.02)    # rad
        self.declare_parameter('ori_std_yaw', 0.08)  # rad
        self.declare_parameter('gyro_std', 0.02)     # rad/s

        self.in_topic = self.get_parameter('in_topic').value
        self.out_topic = self.get_parameter('out_topic').value

        self.ori_std_rp = float(self.get_parameter('ori_std_rp').value)
        self.ori_std_yaw = float(self.get_parameter('ori_std_yaw').value)
        self.gyro_std = float(self.get_parameter('gyro_std').value)

        self.pub = self.create_publisher(Imu, self.out_topic, 50)
        self.sub = self.create_subscription(Imu, self.in_topic, self.cb, 50)

        self.get_logger().info(
            f"Republish {self.in_topic} -> {self.out_topic} with covariance"
        )

    def cb(self, msg: Imu):
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.angular_velocity = msg.angular_velocity
        out.linear_acceleration = msg.linear_acceleration

        # === 关键修复：协方差必须是长度 9，且每个元素都是 float ===
        rp_var = float(self.ori_std_rp ** 2)
        yaw_var = float(self.ori_std_yaw ** 2)
        gyro_var = float(self.gyro_std ** 2)
        acc_var = float(0.5 ** 2)

        out.orientation_covariance = [
            rp_var, 0.0,   0.0,
            0.0,   rp_var, 0.0,
            0.0,   0.0,   yaw_var
        ]

        out.angular_velocity_covariance = [
            gyro_var, 0.0,     0.0,
            0.0,     gyro_var, 0.0,
            0.0,     0.0,     gyro_var
        ]

        out.linear_acceleration_covariance = [
            acc_var, 0.0,   0.0,
            0.0,   acc_var, 0.0,
            0.0,   0.0,   acc_var
        ]

        self.pub.publish(out)

def main():
    rclpy.init()
    node = ImuCovFix()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

