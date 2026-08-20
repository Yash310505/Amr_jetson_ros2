import math
from collections import deque
import time

import serial

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class SerialControlNode(Node):

    def __init__(self):
        super().__init__("serial_control_node")

        # ==================================================
        # Serial configuration
        # ==================================================

        self.serial_port = "/dev/ttyACM0"
        self.baud_rate = 115200

        try:
            self.ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.baud_rate,
                timeout=0.02
            )

            # Arduino UNO R4 resets when the serial port opens.
            time.sleep(2.0)
            self.ser.reset_input_buffer()

        except serial.SerialException as error:
            self.get_logger().error(
                f"Could not open {self.serial_port}: {error}"
            )
            raise

        # ==================================================
        # Robot parameters
        # ==================================================

        self.wheel_diameter = 0.10
        self.wheel_base = 0.375
        self.ticks_per_rev = 96.0

        self.wheel_circumference = (
            math.pi * self.wheel_diameter
        )

        # Maximum commands used during initial testing.
        self.max_linear_velocity = 0.30
        self.max_angular_velocity = 1.00

        # ==================================================
        # Odometry variables
        # ==================================================

        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.prev_time = None

        # Smooth encoder velocity over five messages.
        # At approximately 20 Hz this gives a 0.25-second
        # measurement window and removes tick quantization spikes.
        self.velocity_distance_history = deque(maxlen=5)
        self.velocity_heading_history = deque(maxlen=5)
        self.velocity_dt_history = deque(maxlen=5)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # ==================================================
        # ROS publishers and subscribers
        # ==================================================

        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            "/cmd_vel_motor",
            self.cmd_vel_callback,
            10
        )

        self.odom_publisher = self.create_publisher(
            Odometry,
            "/odom",
            10
        )

        # TF broadcaster disabled; robot_localization publishes odom -> base_link

        # Read Arduino serial data every 20 milliseconds.
        self.serial_timer = self.create_timer(
            0.02,
            self.read_serial
        )

        self.get_logger().info(
            f"Serial control node started on "
            f"{self.serial_port} at {self.baud_rate} baud"
        )

    # ======================================================
    # Send CMD velocity command to Arduino
    # ======================================================

    def send_cmd_vel(self, linear_velocity, angular_velocity):

        linear_velocity = max(
            -self.max_linear_velocity,
            min(self.max_linear_velocity, linear_velocity)
        )

        angular_velocity = max(
            -self.max_angular_velocity,
            min(self.max_angular_velocity, angular_velocity)
        )

        command = (
            f"CMD,"
            f"{linear_velocity:.3f},"
            f"{angular_velocity:.3f}\n"
        )

        try:
            if self.ser.is_open:
                self.ser.write(command.encode("utf-8"))

        except serial.SerialException as error:
            self.get_logger().error(
                f"Serial write error: {error}"
            )

    # ======================================================
    # Receive /cmd_vel from ROS 2
    # ======================================================

    def cmd_vel_callback(self, msg):

        linear_velocity = msg.linear.x
        angular_velocity = msg.angular.z

        self.get_logger().info(
            f"Sending CMD: "
            f"linear={linear_velocity:.3f} m/s, "
            f"angular={angular_velocity:.3f} rad/s"
        )

        self.send_cmd_vel(
            linear_velocity,
            angular_velocity
        )

    # ======================================================
    # Read serial data from Arduino
    # ======================================================

    def read_serial(self):

        try:
            while self.ser.in_waiting > 0:

                line = (
                    self.ser.readline()
                    .decode("utf-8", errors="ignore")
                    .strip()
                )

                if not line:
                    continue

                # Encoder format expected in Step 2:
                # ENC,left_ticks,right_ticks

                if line.startswith("ENC,"):
                    self.process_encoder_message(line)

        except serial.SerialException as error:
            self.get_logger().error(
                f"Serial read error: {error}"
            )

    # ======================================================
    # Process encoder message
    # ======================================================

    def process_encoder_message(self, line):

        try:
            parts = line.split(",")

            if len(parts) != 3:
                self.get_logger().warning(
                    f"Invalid encoder message: {line}"
                )
                return

            left_ticks = int(parts[1])
            right_ticks = int(parts[2])

            self.update_odometry(
                left_ticks,
                right_ticks
            )

        except ValueError:
            self.get_logger().warning(
                f"Invalid encoder values: {line}"
            )

    # ======================================================
    # Calculate wheel odometry
    # ======================================================

    def update_odometry(self, left_ticks, right_ticks):

        now = self.get_clock().now()

        if self.prev_left_ticks is None:
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.prev_time = now
            return

        dt = (
            now - self.prev_time
        ).nanoseconds / 1e9

        if dt <= 0.0:
            return

        left_tick_difference = -(
            left_ticks - self.prev_left_ticks
        )

        # Right encoder direction is inverted for the current
        # motor and encoder mounting direction.
        right_tick_difference = -(
            right_ticks - self.prev_right_ticks
        )

        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks
        self.prev_time = now

        left_distance = (
            left_tick_difference
            / self.ticks_per_rev
            * self.wheel_circumference
        )

        right_distance = (
            right_tick_difference
            / self.ticks_per_rev
            * self.wheel_circumference
        )

        distance = (
            left_distance + right_distance
        ) / 2.0

        change_in_heading = (
            right_distance - left_distance
        ) / self.wheel_base

        middle_heading = (
            self.theta + change_in_heading / 2.0
        )

        self.x += distance * math.cos(middle_heading)
        self.y += distance * math.sin(middle_heading)
        self.theta += change_in_heading

        # Keep heading between -pi and +pi.
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Calculate velocity over several encoder messages
        # instead of one message. With 96 ticks/revolution,
        # one-message velocity is highly quantized and can
        # contain large spikes that the EKF integrates.

        self.velocity_distance_history.append(distance)
        self.velocity_heading_history.append(
            change_in_heading
        )
        self.velocity_dt_history.append(dt)

        velocity_window_dt = sum(
            self.velocity_dt_history
        )

        if velocity_window_dt > 0.0:
            linear_velocity = (
                sum(self.velocity_distance_history)
                / velocity_window_dt
            )

            angular_velocity = (
                sum(self.velocity_heading_history)
                / velocity_window_dt
            )
        else:
            linear_velocity = 0.0
            angular_velocity = 0.0

        self.publish_odometry(
            now,
            linear_velocity,
            angular_velocity
        )

    # ======================================================
    # Publish /odom and odom -> base_link TF
    # ======================================================

    def publish_odometry(
        self,
        now,
        linear_velocity,
        angular_velocity
    ):

        orientation_z = math.sin(self.theta / 2.0)
        orientation_w = math.cos(self.theta / 2.0)

        odom = Odometry()

        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = orientation_z
        odom.pose.pose.orientation.w = orientation_w

        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = angular_velocity

        self.odom_publisher.publish(odom)

        transform = TransformStamped()

        transform.header.stamp = now.to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = orientation_z
        transform.transform.rotation.w = orientation_w

        # TF transmission disabled; robot_localization publishes odom -> base_link

    # ======================================================
    # Stop motors and close serial port
    # ======================================================

    def shutdown(self):

        self.get_logger().info(
            "Stopping motors and closing serial port"
        )

        try:
            if self.ser.is_open:
                self.send_cmd_vel(0.0, 0.0)
                time.sleep(0.1)
                self.ser.close()

        except serial.SerialException as error:
            self.get_logger().error(
                f"Serial shutdown error: {error}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = SerialControlNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f"Serial control node error: {error}")

    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
