import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class FakeOdomNode(Node):

    def __init__(self):
        super().__init__('fake_odom_node')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        # Robot position
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        # Robot velocity
        self.vx = 0.0
        self.vth = 0.0

        self.last_time = self.get_clock().now()
        self.last_cmd_time = self.get_clock().now()

        # 20 Hz update rate
        self.timer = self.create_timer(0.05, self.update_odom)

        self.get_logger().info('cmd_vel based fake odom started with auto stop')

    def cmd_callback(self, msg):
        self.vx = msg.linear.x
        self.vth = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def quaternion_from_yaw(self, yaw):
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        return qz, qw

    def update_odom(self):
        current_time = self.get_clock().now()

        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Stop robot in RViz if no new cmd_vel is received
        cmd_age = (current_time - self.last_cmd_time).nanoseconds / 1e9

        if cmd_age > 0.2:
            self.vx = 0.0
            self.vth = 0.0

        delta_x = self.vx * math.cos(self.th) * dt
        delta_y = self.vx * math.sin(self.th) * dt
        delta_th = self.vth * dt

        self.x += delta_x
        self.y += delta_y
        self.th += delta_th

        qz, qw = self.quaternion_from_yaw(self.th)

        now_msg = current_time.to_msg()

        # Publish odom topic
        odom = Odometry()
        odom.header.stamp = now_msg
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.vth

        self.odom_pub.publish(odom)

        # Publish TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = now_msg
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)

    node = FakeOdomNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
