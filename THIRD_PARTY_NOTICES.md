# Third-Party Notices

This repository ports components of the ROS 1 RoboMaster control stack to ROS 2 Humble. Upstream copyrights and licenses are retained as noted below.

## rm-controls/rm_control

- **Upstream**: https://github.com/rm-controls/rm_control
- **License**: BSD 3-Clause (`Copyright (c) 2021, Qiayuan Liao`)
- **Ported / derived packages**: `rm_msgs`, `rm_common`, `rm_dbus`, `rm_hw`
- **Notes**: Message layouts (`DbusData`, `LowpassData`, `ActuatorState`, `EnableImuTrigger`), actuator coefficients, CAN frame encodings, DR16/DBUS unpacking, and the second-order Butterworth low-pass filter follow the upstream design and are adapted for ROS 2 (`rclcpp`, `builtin_interfaces`, `std::thread`, and `ros2_control`).

## ros2_control hardware interface template

- **Source**: Stogl Robotics Consulting UG (haftungsbeschränkt) `ros2_control` plugin template
- **License**: Apache License 2.0
- **Affected files**: `src/rm_hardware_interface/include/rm_hardware_interface/visibility_control.h`, `src/rm_hardware_interface/include/rm_hardware_interface/rm_hardware_interface.hpp`, `src/rm_hardware_interface/src/rm_hardware_interface.cpp`, `src/rm_hardware_interface/test/test_rm_hardware_interface.cpp`
- **Notes**: Original Apache-2.0 file headers are preserved in each file. The previously vendored copy of `ros2_control` (`src/ros2_control/`) has been removed; install `ros-humble-ros2-control` via `apt` or `rosdep`.
