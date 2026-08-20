from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():

    return LaunchDescription([

        Node(
            package='encoder_odom',
            executable='encoder_odom_node',
            name='encoder_odom'
        ),

        ExecuteProcess(
            cmd=[
                'ros2',
                'launch',
                'rplidar_ros',
                'rplidar_a1_launch.py'
            ],
            output='screen'
        ),

        Node(
            package='imu_mpu9255',
            executable='imu_node',
            name='imu_node'
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '0','0','0.20',
                '0','0','0',
                'base_link',
                'laser'
            ]
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '0','0','0.10',
                '0','0','0',
                'base_link',
                'imu_link'
            ]
        ),

    ])
