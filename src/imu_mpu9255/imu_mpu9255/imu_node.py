import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus
import math

MPU_ADDR = 0x68

PWR_MGMT_1 = 0x6B
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43


class MPU9255Node(Node):

    def __init__(self):
        super().__init__('mpu9255_node')

        self.publisher_ = self.create_publisher(Imu, '/imu/data', 10)
        self.bus = smbus.SMBus(1)

        self.bus.write_byte_data(MPU_ADDR, PWR_MGMT_1, 0)

        self.timer = self.create_timer(0.05, self.publish_imu)

        self.get_logger().info('MPU9255 node with roll/pitch orientation started')

    def read_word(self, reg):
        high = self.bus.read_byte_data(MPU_ADDR, reg)
        low = self.bus.read_byte_data(MPU_ADDR, reg + 1)

        value = (high << 8) + low

        if value >= 0x8000:
            value = -((65535 - value) + 1)

        return value

    def euler_to_quaternion(self, roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = [0.0, 0.0, 0.0, 1.0]

        q[0] = sr * cp * cy - cr * sp * sy
        q[1] = cr * sp * cy + sr * cp * sy
        q[2] = cr * cp * sy - sr * sp * cy
        q[3] = cr * cp * cy + sr * sp * sy

        return q

    def publish_imu(self):
        msg = Imu()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        ax_raw = self.read_word(ACCEL_XOUT_H)
        ay_raw = self.read_word(ACCEL_XOUT_H + 2)
        az_raw = self.read_word(ACCEL_XOUT_H + 4)

        gx_raw = self.read_word(GYRO_XOUT_H)
        gy_raw = self.read_word(GYRO_XOUT_H + 2)
        gz_raw = self.read_word(GYRO_XOUT_H + 4)

        ax = ax_raw / 16384.0
        ay = ay_raw / 16384.0
        az = az_raw / 16384.0

        gx = gx_raw / 131.0
        gy = gy_raw / 131.0
        gz = gz_raw / 131.0

        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        yaw = 0.0

        q = self.euler_to_quaternion(roll, pitch, yaw)

        msg.orientation.x = q[0]
        msg.orientation.y = q[1]
        msg.orientation.z = q[2]
        msg.orientation.w = q[3]

        msg.orientation_covariance[0] = 0.05
        msg.orientation_covariance[4] = 0.05
        msg.orientation_covariance[8] = 0.50

        msg.linear_acceleration.x = ax * 9.81
        msg.linear_acceleration.y = ay * 9.81
        msg.linear_acceleration.z = az * 9.81

        msg.angular_velocity.x = math.radians(gx)
        msg.angular_velocity.y = math.radians(gy)
        msg.angular_velocity.z = math.radians(gz)

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MPU9255Node()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
