#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped


def quat_to_yaw(qx, qy, qz, qw):
    # Z-up yaw
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class PoseToPoseCov(Node):
    def __init__(self):
        super().__init__('pose_to_posecov')

        # topics
        self.declare_parameter('in_topic', '/vehicle_pose')          # PoseStamped
        self.declare_parameter('out_topic', '/vehicle_pose_cov')     # PoseWithCovarianceStamped

        # output rate (Hz); 0 = no throttle
        self.declare_parameter('out_rate', 5.0)

        # normal covariance (std)
        self.declare_parameter('pos_std', 0.40)      # m  (越大越不信ICP位置)
        self.declare_parameter('yaw_std', 0.30)      # rad(越大越不信ICP航向)

        # outlier gate
        self.declare_parameter('gate_enable', True)
        self.declare_parameter('pos_jump_thresh', 0.50)          # m
        self.declare_parameter('yaw_jump_thresh_deg', 20.0)      # deg
        # outlier_mode: "drop" or "inflate"
        self.declare_parameter('outlier_mode', 'inflate')
        # if inflate: use huge covariance
        self.declare_parameter('outlier_pos_std', 5.0)           # m
        self.declare_parameter('outlier_yaw_std', 3.14)          # rad (~180deg)

        self.in_topic = self.get_parameter('in_topic').value
        self.out_topic = self.get_parameter('out_topic').value

        self.out_rate = float(self.get_parameter('out_rate').value)
        self.pos_std = float(self.get_parameter('pos_std').value)
        self.yaw_std = float(self.get_parameter('yaw_std').value)

        self.gate_enable = bool(self.get_parameter('gate_enable').value)
        self.pos_jump_thresh = float(self.get_parameter('pos_jump_thresh').value)
        self.yaw_jump_thresh = math.radians(float(self.get_parameter('yaw_jump_thresh_deg').value))
        self.outlier_mode = str(self.get_parameter('outlier_mode').value).strip().lower()
        self.outlier_pos_std = float(self.get_parameter('outlier_pos_std').value)
        self.outlier_yaw_std = float(self.get_parameter('outlier_yaw_std').value)

        self.pub = self.create_publisher(PoseWithCovarianceStamped, self.out_topic, 10)
        self.sub = self.create_subscription(PoseStamped, self.in_topic, self.cb, 50)

        self.last_pub_t = None
        self.last_good = None  # (x,y,yaw)

        self.get_logger().info(
            f"pose_to_posecov: {self.in_topic} -> {self.out_topic}, out_rate={self.out_rate}Hz, "
            f"gate={self.gate_enable}, mode={self.outlier_mode}, "
            f"pos_th={self.pos_jump_thresh}m, yaw_th={math.degrees(self.yaw_jump_thresh):.1f}deg"
        )

    def make_cov36(self, pos_std, yaw_std):
        cov = [0.0] * 36
        # x,y
        cov[0] = float(pos_std * pos_std)
        cov[7] = float(pos_std * pos_std)
        # yaw
        cov[35] = float(yaw_std * yaw_std)
        # 其余给很大，避免被误用
        big = 1e6
        cov[14] = big  # z
        cov[21] = big  # roll
        cov[28] = big  # pitch
        return cov

    def should_throttle(self):
        if self.out_rate <= 0.0:
            return False
        now = self.get_clock().now()
        if self.last_pub_t is None:
            return False
        dt = (now - self.last_pub_t).nanoseconds * 1e-9
        return dt < (1.0 / self.out_rate)

    def cb(self, msg: PoseStamped):
        if self.should_throttle():
            return

        x = msg.pose.position.x
        y = msg.pose.position.y
        q = msg.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return

        # outlier check vs last_good
        is_outlier = False
        if self.gate_enable and (self.last_good is not None):
            x0, y0, yaw0 = self.last_good
            dpos = math.hypot(x - x0, y - y0)
            dyaw = abs(wrap_pi(yaw - yaw0))
            if (dpos > self.pos_jump_thresh) or (dyaw > self.yaw_jump_thresh):
                is_outlier = True
                self.get_logger().warn(
                    f"OUTLIER: dpos={dpos:.3f}m dyaw={math.degrees(dyaw):.1f}deg "
                    f"(th {self.pos_jump_thresh}m, {math.degrees(self.yaw_jump_thresh):.1f}deg)"
                )

        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.pose.pose = msg.pose

        if is_outlier:
            if self.outlier_mode == 'drop':
                # 直接不发布这一帧（EKF就不会看到它）
                return
            else:
                # inflate：发布但协方差给非常大，让EKF几乎忽略
                out.pose.covariance = self.make_cov36(self.outlier_pos_std, self.outlier_yaw_std)
                # 注意：不要更新 last_good，避免“坏点”污染基准
        else:
            out.pose.covariance = self.make_cov36(self.pos_std, self.yaw_std)
            self.last_good = (x, y, yaw)

        self.pub.publish(out)
        self.last_pub_t = self.get_clock().now()


def main():
    rclpy.init()
    node = PoseToPoseCov()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

