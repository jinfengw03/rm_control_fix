# rm_control_fix

ROS 2 Humble port of the core hardware stack from [rm-controls/rm_control](https://github.com/rm-controls/rm_control), covering CAN-based motor/IMU/ToF drivers, DJI DR16/DBUS remote control input, signal/IMU filtering, and a `ros2_control` `SystemInterface` plugin.

## Architecture

```mermaid
flowchart LR
    DBUS[DR16 Serial<br/>100000 8E1] --> DNode[rm_dbus_node]
    DNode -->|/dbus_data| Ctrl[ROS 2 Controllers]
    CAN[SocketCAN<br/>can0 / can1] <--> HW[rm_hw<br/>CanBus + GpioManager]
    HW <--> HI[rm_hardware_interface<br/>SystemInterface Plugin]
    Filters[rm_common<br/>LPF + IMU Complementary Filter] --> HI
    HI <-->|ros2_control| Ctrl
    HI -->|/actuator_states| Mon[Telemetry / Diagnostics]
    Srv[/enable_imu_trigger/] --> HI
```

## Packages

| Package | Role |
|---|---|
| [rm_msgs](src/rm_msgs) | `ActuatorState.msg`, `DbusData.msg`, `LowpassData.msg`, and `EnableImuTrigger.srv` |
| [rm_common](src/rm_common) | Math utilities, 2nd-order Butterworth low-pass filter (`LowpassFilter` / `LowpassFilterNode`), and complementary IMU filter |
| [rm_dbus](src/rm_dbus) | DJI DR16/DBUS serial driver (`100000 8E1`) and `rm_dbus_node` publisher |
| [rm_hw](src/rm_hw) | Pure CAN protocol codecs, `SocketCAN` receiver thread, `CanBus`, and sysfs `GpioManager` |
| [rm_hardware_interface](src/rm_hardware_interface) | `ros2_control` `SystemInterface` plugin wrapping `rm_hw` for joints, IMUs, ToF sensors, and GPIOs |

## Key Fixes Over the Initial Draft

- **Workspace & packaging**: Removed the vendored `src/ros2_control/` snapshot, empty stub headers, and ROS 1 `xmlrpcpp` dependencies; fixed `CMakeLists.txt` include installs, C++17 builds, and package metadata.
- **`rm_common`**: Fixed the stray early `return` and flipped `out_[1]` sign in the Butterworth low-pass filter, removed `1 / tan(0)` initialization, decoupled filters from `rclcpp::Node`, and added a self-contained complementary IMU filter.
- **`rm_dbus`**: Fixed `termios2` flags for true `100000 8E1`, moved `fd` validation before `ioctl`, switched `::read()` to signed `ssize_t` with full 18-byte framing, and implemented `DBusNode` with config and launch files.
- **`rm_hw`**: Fixed `CanBus` member initialization order and the broken `if/else if` nesting that skipped Cheetah, IMU, and ToF frames; fixed `8192`-count encoder wraparound; replaced raw `pthread_t` busy-waiting with `std::atomic` + `std::thread`; fixed the GPIO `*value` pointer bug and `close(-1)`.
- **`rm_hardware_interface`**: Completed `on_init`, `on_configure`, `on_cleanup`, `on_activate`, `on_deactivate`, `read`, and `write` for joints, IMUs, ToF sensors, and GPIOs, plus `ActuatorState` telemetry, `EnableImuTrigger` service, and `mock_mode` support.

## Build & Run (ROS 2 Humble)

```bash
export ROS_DISTRO=humble
source /opt/ros/${ROS_DISTRO}/setup.bash

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/jinfengw03/rm_control_fix.git

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

Launch the DBUS node:

```bash
ros2 launch rm_dbus rm_dbus.launch.py
```

An example `ros2_control` URDF fragment configuring a RoboMaster motor, IMU, ToF sensor, and GPIO is provided at [src/rm_hardware_interface/config/rm_robot.ros2_control.xacro](src/rm_hardware_interface/config/rm_robot.ros2_control.xacro). Setting `<param name="mock_mode">true</param>` allows loading the plugin without physical CAN or sysfs GPIO hardware.

## Testing

Standalone host checks (no ROS 2 installation required):

```bash
mkdir -p tests/build
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_common/include tests/cpp/test_math_and_filters.cpp -o tests/build/test_math_and_filters
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_dbus/include tests/cpp/test_dbus_protocol.cpp -o tests/build/test_dbus_protocol
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_hw/include -Isrc/rm_common/include tests/cpp/test_can_protocol.cpp -o tests/build/test_can_protocol
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_hw/include tests/cpp/test_gpio_sysfs.cpp -o tests/build/test_gpio_sysfs
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_hardware_interface/include tests/cpp/test_config_parser.cpp -o tests/build/test_config_parser
for t in tests/build/test_*; do "./$t"; done

PYTHONDONTWRITEBYTECODE=1 pytest -v tests/test_workspace_integrity.py
```

## License

Derived from [rm-controls/rm_control](https://github.com/rm-controls/rm_control) under the [BSD 3-Clause License](LICENSE). `rm_hardware_interface` retains Apache-2.0 headers from the `ros2_control` plugin template; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
