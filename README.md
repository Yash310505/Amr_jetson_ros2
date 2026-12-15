# AMR ROS 2 Workspace

Consolidated ROS 2 workspace for migration from Raspberry Pi to NVIDIA Jetson Orin Nano 8GB.

**Team project. My contribution (Yash Chavan):** sourced and wired the motors, encoders, LiDAR and IMU, and set up the Raspberry Pi to Arduino serial link; also contributed to testing and troubleshooting.

## Platform

- Ubuntu 22.04
- ROS 2 Humble
- NVIDIA Jetson Orin Nano 8GB

## Packages

- amr_bringup
- amr_description
- encoder_odom
- fake_odom
- imu_mpu9255
- imu_serial
- robot_serial_control

## Deployment files

- Nav2 configuration: deployment/config/nav2
- SLAM configuration: deployment/config/slam
- Saved maps: deployment/maps

## Build commands

1. `source /opt/ros/humble/setup.bash`
2. `rosdep install --from-paths src --ignore-src --rosdistro humble -r -y`
3. `colcon build --symlink-install`
4. `source install/setup.bash`

## Hardware note

Sensors were disconnected during migration. The encoder and motor-control nodes currently default to `/dev/ttyACM0`. Stable device paths will be configured after connecting the hardware to the Jetson.
