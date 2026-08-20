#!/usr/bin/env python3

import rclpy

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class AngularVelocityController(Node):

    def __init__(self):
        super().__init__("angular_velocity_controller")

        # Direction-specific calibration values.
        self.declare_parameter(
            "positive_turn_feedforward",
            3.00
        )

        self.declare_parameter(
            "negative_turn_feedforward",
            4.67
        )

        self.declare_parameter(
            "turn_kp",
            1.00
        )

        self.declare_parameter(
            "max_angular_output",
            1.60
        )

        self.declare_parameter(
            "turn_deadband",
            0.03
        )

        self.declare_parameter(
            "imu_timeout",
            0.25
        )

        self.declare_parameter(
            "command_timeout",
            0.50
        )

        self.declare_parameter(
            "filter_alpha",
            0.25
        )

        self.positive_feedforward = float(
            self.get_parameter(
                "positive_turn_feedforward"
            ).value
        )

        self.negative_feedforward = float(
            self.get_parameter(
                "negative_turn_feedforward"
            ).value
        )

        self.turn_kp = float(
            self.get_parameter(
                "turn_kp"
            ).value
        )

        self.max_angular_output = float(
            self.get_parameter(
                "max_angular_output"
            ).value
        )

        self.turn_deadband = float(
            self.get_parameter(
                "turn_deadband"
            ).value
        )

        self.imu_timeout = float(
            self.get_parameter(
                "imu_timeout"
            ).value
        )

        self.command_timeout = float(
            self.get_parameter(
                "command_timeout"
            ).value
        )

        self.filter_alpha = float(
            self.get_parameter(
                "filter_alpha"
            ).value
        )

        self.target_linear = 0.0
        self.target_angular = 0.0

        self.filtered_imu_wz = 0.0
        self.imu_initialized = False

        self.last_command_time = None
        self.last_imu_time = None

        self.motor_publisher = self.create_publisher(
            Twist,
            "/cmd_vel_motor",
            10
        )

        self.create_subscription(
            Twist,
            "/cmd_vel",
            self.command_callback,
            10
        )

        self.create_subscription(
            Imu,
            "/imu",
            self.imu_callback,
            qos_profile_sensor_data
        )

        # Publish motor commands at 10 Hz.
        self.timer = self.create_timer(
            0.10,
            self.control_loop
        )

        self.get_logger().info(
            "Angular controller started: "
            f"positive_ff={self.positive_feedforward:.2f}, "
            f"negative_ff={self.negative_feedforward:.2f}, "
            f"kp={self.turn_kp:.2f}, "
            f"max_output={self.max_angular_output:.2f}, "
            "rate=10 Hz"
        )

    def current_time(self):
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    def command_callback(self, msg):
        self.target_linear = float(
            msg.linear.x
        )

        self.target_angular = float(
            msg.angular.z
        )

        self.last_command_time = self.current_time()

    def imu_callback(self, msg):
        raw_wz = float(
            msg.angular_velocity.z
        )

        if not self.imu_initialized:
            self.filtered_imu_wz = raw_wz
            self.imu_initialized = True

        else:
            alpha = self.filter_alpha

            self.filtered_imu_wz = (
                alpha * raw_wz
                + (1.0 - alpha)
                * self.filtered_imu_wz
            )

        self.last_imu_time = self.current_time()

    @staticmethod
    def clamp(value, minimum, maximum):
        return max(
            minimum,
            min(maximum, value)
        )

    def publish_stop(self):
        stop_message = Twist()
        self.motor_publisher.publish(
            stop_message
        )

    def control_loop(self):
        now = self.current_time()

        # Stop when no recent velocity command exists.
        if (
            self.last_command_time is None
            or now - self.last_command_time
            > self.command_timeout
        ):
            self.publish_stop()
            return

        output_message = Twist()

        output_message.linear.x = (
            self.target_linear
        )

        target = self.target_angular

        # Straight motion does not require IMU feedback.
        if abs(target) <= self.turn_deadband:
            output_message.angular.z = 0.0

            self.motor_publisher.publish(
                output_message
            )

            return

        # Do not turn without fresh IMU information.
        if (
            not self.imu_initialized
            or self.last_imu_time is None
            or now - self.last_imu_time
            > self.imu_timeout
        ):
            self.publish_stop()
            return

        if target > 0.0:
            feedforward = (
                self.positive_feedforward
            )
        else:
            feedforward = (
                self.negative_feedforward
            )

        error = (
            target
            - self.filtered_imu_wz
        )

        angular_output = (
            feedforward * target
            + self.turn_kp * error
        )

        angular_output = self.clamp(
            angular_output,
            -self.max_angular_output,
            self.max_angular_output
        )

        output_message.angular.z = (
            angular_output
        )

        self.motor_publisher.publish(
            output_message
        )


def main(args=None):
    rclpy.init(args=args)

    node = AngularVelocityController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
