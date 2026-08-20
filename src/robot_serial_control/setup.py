from glob import glob
from setuptools import setup

package_name = 'robot_serial_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr_robot',
    maintainer_email='amr_robot@todo.todo',
    description='ROS2 serial control for Arduino robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_node = robot_serial_control.serial_node:main',
            'imu_turn_controller = robot_serial_control.imu_turn_controller:main',
            'angular_velocity_controller = robot_serial_control.angular_velocity_controller:main',
        ],
    },
)
