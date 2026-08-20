#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from smbus import SMBus


class ImuPublisher(Node):

    BUS_NUMBER = 1
    MPU_ADDRESS = 0x68

    WHO_AM_I = 0x75
    PWR_MGMT_1 = 0x6B
    PWR_MGMT_2 = 0x6C
    SMPLRT_DIV = 0x19
    CONFIG = 0x1A
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C
    ACCEL_CONFIG_2 = 0x1D
    ACCEL_XOUT_H = 0x3B

    ACCEL_SCALE = 16384.0
    GYRO_SCALE = 131.0
    GRAVITY = 9.80665

    def __init__(self):
        super().__init__('imu_publisher')

        self.publisher = self.create_publisher(
            Imu,
            '/imu',
            qos_profile_sensor_data
        )

        self.bus = SMBus(self.BUS_NUMBER)

        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0

        self.last_error_time = 0.0

        self.check_sensor()
        self.configure_sensor()
        self.calibrate_gyroscope()

        self.timer = self.create_timer(
            0.02,
            self.publish_imu
        )

        self.get_logger().info(
            'MPU-6500 publishing /imu at 50 Hz'
        )

    @staticmethod
    def signed_16(high_byte, low_byte):
        value = (high_byte << 8) | low_byte

        if value >= 32768:
            value -= 65536

        return value

    def write_register(self, register, value):
        self.bus.write_byte_data(
            self.MPU_ADDRESS,
            register,
            value
        )

    def check_sensor(self):
        who_am_i = self.bus.read_byte_data(
            self.MPU_ADDRESS,
            self.WHO_AM_I
        )

        self.get_logger().info(
            f'WHO_AM_I = 0x{who_am_i:02X}'
        )

        if who_am_i != 0x70:
            raise RuntimeError(
                'MPU-6500 not detected. '
                f'Received 0x{who_am_i:02X}'
            )

    def configure_sensor(self):
        # Reset the MPU-6500.
        self.write_register(self.PWR_MGMT_1, 0x80)
        time.sleep(0.10)

        # Wake it and use the gyroscope clock.
        self.write_register(self.PWR_MGMT_1, 0x01)
        self.write_register(self.PWR_MGMT_2, 0x00)

        # Digital low-pass filter.
        self.write_register(self.CONFIG, 0x03)
        self.write_register(self.ACCEL_CONFIG_2, 0x03)

        # Sample-rate divider.
        self.write_register(self.SMPLRT_DIV, 0x04)

        # Gyroscope range: +/-250 degrees/second.
        self.write_register(self.GYRO_CONFIG, 0x00)

        # Accelerometer range: +/-2 g.
        self.write_register(self.ACCEL_CONFIG, 0x00)

        time.sleep(0.10)

        self.get_logger().info(
            'MPU-6500 configuration completed'
        )

    def read_sensor(self):
        data = self.bus.read_i2c_block_data(
            self.MPU_ADDRESS,
            self.ACCEL_XOUT_H,
            14
        )

        accel_x = self.signed_16(data[0], data[1])
        accel_y = self.signed_16(data[2], data[3])
        accel_z = self.signed_16(data[4], data[5])

        gyro_x = self.signed_16(data[8], data[9])
        gyro_y = self.signed_16(data[10], data[11])
        gyro_z = self.signed_16(data[12], data[13])

        return (
            accel_x,
            accel_y,
            accel_z,
            gyro_x,
            gyro_y,
            gyro_z
        )

    def calibrate_gyroscope(self):
        sample_count = 300

        gyro_x_sum = 0.0
        gyro_y_sum = 0.0
        gyro_z_sum = 0.0

        self.get_logger().info(
            'Keep the robot completely stationary '
            'while the gyroscope calibrates...'
        )

        time.sleep(0.5)

        for _ in range(sample_count):
            (
                _,
                _,
                _,
                gyro_x,
                gyro_y,
                gyro_z
            ) = self.read_sensor()

            gyro_x_sum += gyro_x
            gyro_y_sum += gyro_y
            gyro_z_sum += gyro_z

            time.sleep(0.005)

        self.gyro_bias_x = gyro_x_sum / sample_count
        self.gyro_bias_y = gyro_y_sum / sample_count
        self.gyro_bias_z = gyro_z_sum / sample_count

        self.get_logger().info(
            'Gyroscope calibration completed: '
            f'x={self.gyro_bias_x:.2f}, '
            f'y={self.gyro_bias_y:.2f}, '
            f'z={self.gyro_bias_z:.2f}'
        )

    def publish_imu(self):
        try:
            (
                accel_x_raw,
                accel_y_raw,
                accel_z_raw,
                gyro_x_raw,
                gyro_y_raw,
                gyro_z_raw
            ) = self.read_sensor()

            accel_x = (
                accel_x_raw / self.ACCEL_SCALE
            ) * self.GRAVITY

            accel_y = (
                accel_y_raw / self.ACCEL_SCALE
            ) * self.GRAVITY

            accel_z = (
                accel_z_raw / self.ACCEL_SCALE
            ) * self.GRAVITY

            gyro_x_dps = (
                gyro_x_raw - self.gyro_bias_x
            ) / self.GYRO_SCALE

            gyro_y_dps = (
                gyro_y_raw - self.gyro_bias_y
            ) / self.GYRO_SCALE

            gyro_z_dps = (
                gyro_z_raw - self.gyro_bias_z
            ) / self.GYRO_SCALE

            msg = Imu()

            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            msg.header.frame_id = 'imu_link'

            # MPU-6500 does not calculate absolute
            # orientation by itself.
            msg.orientation.x = 0.0
            msg.orientation.y = 0.0
            msg.orientation.z = 0.0
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0

            msg.angular_velocity.x = math.radians(
                gyro_x_dps
            )

            msg.angular_velocity.y = math.radians(
                gyro_y_dps
            )

            msg.angular_velocity.z = math.radians(
                gyro_z_dps
            )

            msg.angular_velocity_covariance[0] = 0.0004
            msg.angular_velocity_covariance[4] = 0.0004
            msg.angular_velocity_covariance[8] = 0.0004

            msg.linear_acceleration.x = accel_x
            msg.linear_acceleration.y = accel_y
            msg.linear_acceleration.z = accel_z

            msg.linear_acceleration_covariance[0] = 0.04
            msg.linear_acceleration_covariance[4] = 0.04
            msg.linear_acceleration_covariance[8] = 0.04

            self.publisher.publish(msg)

        except OSError as error:
            current_time = time.monotonic()

            if current_time - self.last_error_time > 1.0:
                self.get_logger().error(
                    f'I2C read error: {error}'
                )

                self.last_error_time = current_time

    def destroy_node(self):
        try:
            self.bus.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = ImuPublisher()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
