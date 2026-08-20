import math
import serial

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class EncoderOdomNode(Node):

    def __init__(self):
        super().__init__('encoder_odom_node')

        # Arduino serial settings
        self.port = '/dev/ttyACM0'
        self.baud = 115200

        # Robot physical values
        self.wheel_radius = 0.05          # 100 mm wheel diameter = 0.05 m radius
        self.wheel_base = 0.35            # CHANGE this after measuring left-right wheel distance
        self.ticks_per_rev = 71.0       # CHANGE this according to your encoder

        # Robot position
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.prev_time = self.get_clock().now()

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            self.get_logger().info(f'Connected to Arduino on {self.port}')
        except Exception as e:
            self.get_logger().error(f'Could not open serial port {self.port}: {e}')
            raise e

        self.timer = self.create_timer(0.02, self.read_encoder)

        self.get_logger().info('Encoder odometry node started')

    def read_encoder(self):
        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()

            if not line:
                return

            parts = line.replace(',', ' ').split()

            if len(parts) != 3:
                return

            if parts[0] != 'ENC':
                return

            left_ticks = int(parts[1])
            right_ticks = -int(parts[2])

            self.update_odom(left_ticks, right_ticks)

        except Exception as e:
            self.get_logger().warn(f'Encoder read error: {e}')

    def update_odom(self, left_ticks, right_ticks):
        current_time = self.get_clock().now()

        if self.prev_left_ticks is None:
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.prev_time = current_time
            return

        dt = (current_time - self.prev_time).nanoseconds / 1e9

        if dt <= 0.0:
            return

        delta_left_ticks = left_ticks - self.prev_left_ticks
        delta_right_ticks = right_ticks - self.prev_right_ticks

        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks
        self.prev_time = current_time

        distance_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        dl = delta_left_ticks * distance_per_tick
        dr = delta_right_ticks * distance_per_tick

        dc = (dr + dl) / 2.0
        dth = (dr - dl) / self.wheel_base

        self.x += dc * math.cos(self.th + dth / 2.0)
        self.y += dc * math.sin(self.th + dth / 2.0)
        self.th += dth

        vx = dc / dt
        vth = dth / dt

        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        now_msg = current_time.to_msg()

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

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vth

        self.odom_pub.publish(odom)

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

    node = EncoderOdomNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
