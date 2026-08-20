#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import Imu


class ImuTurnController(Node):

    def __init__(self):
        super().__init__("imu_turn_controller")

        self.declare_parameter("angle_degrees", 90.0)
        self.declare_parameter("fast_command", 0.50)
        self.declare_parameter("slow_command", 0.20)
        self.declare_parameter("slowdown_angle_degrees", 18.0)
        self.declare_parameter("stop_tolerance_degrees", 2.0)
        self.declare_parameter("gyro_bias_time", 3.0)
        self.declare_parameter("imu_wait_timeout", 10.0)
        self.declare_parameter("turn_timeout", 15.0)

        self.target_angle_deg = float(
            self.get_parameter("angle_degrees").value
        )

        self.fast_command = abs(float(
            self.get_parameter("fast_command").value
        ))

        self.slow_command = abs(float(
            self.get_parameter("slow_command").value
        ))

        self.slowdown_angle_deg = abs(float(
            self.get_parameter(
                "slowdown_angle_degrees"
            ).value
        ))

        self.stop_tolerance_deg = abs(float(
            self.get_parameter(
                "stop_tolerance_degrees"
            ).value
        ))

        self.gyro_bias_time = float(
            self.get_parameter("gyro_bias_time").value
        )

        self.imu_wait_timeout = float(
            self.get_parameter("imu_wait_timeout").value
        )

        self.turn_timeout = float(
            self.get_parameter("turn_timeout").value
        )

        self.command_publisher = self.create_publisher(
            Twist,
            "/cmd_vel_motor",
            10
        )

        imu_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        self.imu_subscription = self.create_subscription(
            Imu,
            "/imu",
            self.imu_callback,
            imu_qos
        )

        self.imu_received = False
        self.imu_sample_count = 0

        self.collecting_bias = False
        self.bias_samples = []
        self.gyro_bias = 0.0

        self.integrated_angle = 0.0
        self.previous_stamp = None
        self.previous_corrected_wz = None

        self.turning = False
        self.finished = False

        self.node_start_time = time.monotonic()
        self.bias_start_time = None
        self.turn_start_time = None

        self.last_status_time = 0.0

        self.timer = self.create_timer(
            0.02,
            self.control_loop
        )

        self.get_logger().info(
            f"Target angle: "
            f"{self.target_angle_deg:+.1f} degrees"
        )

        self.get_logger().info(
            "Waiting for BEST_EFFORT /imu messages..."
        )

    def imu_callback(self, msg):
        self.imu_received = True
        self.imu_sample_count += 1

        raw_wz = float(msg.angular_velocity.z)

        if self.collecting_bias:
            self.bias_samples.append(raw_wz)
            return

        stamp = (
            float(msg.header.stamp.sec)
            + float(msg.header.stamp.nanosec)
            / 1_000_000_000.0
        )

        if not self.turning:
            self.previous_stamp = stamp
            self.previous_corrected_wz = None
            return

        corrected_wz = raw_wz - self.gyro_bias

        if (
            self.previous_stamp is not None
            and self.previous_corrected_wz is not None
        ):
            dt = stamp - self.previous_stamp

            if 0.0 < dt < 0.1:
                self.integrated_angle += (
                    0.5
                    * (
                        self.previous_corrected_wz
                        + corrected_wz
                    )
                    * dt
                )

        self.previous_stamp = stamp
        self.previous_corrected_wz = corrected_wz

    def publish_command(self, angular_z):
        message = Twist()

        message.linear.x = 0.0
        message.angular.z = float(angular_z)

        self.command_publisher.publish(message)

    def publish_stop_once(self):
        self.publish_command(0.0)

    def control_loop(self):
        if self.finished:
            self.publish_stop_once()
            return

        now = time.monotonic()

        # ---------------------------------------------
        # Wait for compatible IMU data
        # ---------------------------------------------

        if not self.imu_received:
            if (
                now - self.node_start_time
                > self.imu_wait_timeout
            ):
                self.get_logger().error(
                    "No compatible /imu messages received. "
                    "Check that imu_pub is running with "
                    "ROS_DOMAIN_ID=0."
                )

                self.publish_stop_once()
                self.finished = True

            return

        # ---------------------------------------------
        # Begin gyro bias collection after first sample
        # ---------------------------------------------

        if (
            not self.collecting_bias
            and self.bias_start_time is None
            and not self.turning
        ):
            self.bias_samples.clear()
            self.collecting_bias = True
            self.bias_start_time = now

            self.get_logger().info(
                "/imu connection established."
            )

            self.get_logger().info(
                "Keep the robot stationary for "
                f"{self.gyro_bias_time:.1f} seconds."
            )

            return

        # ---------------------------------------------
        # Finish gyro bias collection
        # ---------------------------------------------

        if self.collecting_bias:
            if (
                now - self.bias_start_time
                < self.gyro_bias_time
            ):
                return

            self.collecting_bias = False

            if len(self.bias_samples) < 50:
                self.get_logger().error(
                    f"Only {len(self.bias_samples)} IMU "
                    "samples were received during bias "
                    "measurement."
                )

                self.publish_stop_once()
                self.finished = True
                return

            self.gyro_bias = (
                sum(self.bias_samples)
                / len(self.bias_samples)
            )

            self.integrated_angle = 0.0
            self.previous_stamp = None
            self.previous_corrected_wz = None

            self.turn_start_time = now
            self.turning = True

            self.get_logger().info(
                f"Gyro bias: "
                f"{self.gyro_bias:+.6f} rad/s "
                f"from {len(self.bias_samples)} samples"
            )

            self.get_logger().info(
                "Starting automatic turn."
            )

            return

        # ---------------------------------------------
        # Automatic turn control
        # ---------------------------------------------

        if not self.turning:
            return

        if (
            now - self.turn_start_time
            > self.turn_timeout
        ):
            self.get_logger().error(
                "Turn timeout reached."
            )

            self.publish_stop_once()
            self.turning = False
            self.finished = True
            return

        current_angle_deg = math.degrees(
            self.integrated_angle
        )

        remaining_deg = (
            self.target_angle_deg
            - current_angle_deg
        )

        if (
            abs(remaining_deg)
            <= self.stop_tolerance_deg
        ):
            self.publish_stop_once()
            self.turning = False
            self.finished = True

            self.get_logger().info(
                f"Turn completed. Measured angle: "
                f"{current_angle_deg:+.2f} degrees"
            )

            return

        direction = (
            1.0 if remaining_deg > 0.0 else -1.0
        )

        if (
            abs(remaining_deg)
            <= self.slowdown_angle_deg
        ):
            command = direction * self.slow_command
        else:
            command = direction * self.fast_command

        self.publish_command(command)

        if now - self.last_status_time >= 0.5:
            self.last_status_time = now

            self.get_logger().info(
                f"Angle: {current_angle_deg:+.2f} deg, "
                f"remaining: {remaining_deg:+.2f} deg, "
                f"command: {command:+.2f}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = ImuTurnController()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(
                node,
                timeout_sec=0.05
            )

    except KeyboardInterrupt:
        pass

    finally:
        for _ in range(10):
            node.publish_command(0.0)
            rclpy.spin_once(
                node,
                timeout_sec=0.01
            )
            time.sleep(0.03)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
