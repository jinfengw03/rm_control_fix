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
    Srv["/enable_imu_trigger"] --> HI
```

## Packages

| Package | Role |
|---|---|
| [rm_msgs](src/rm_msgs) | `ActuatorState.msg`, `DbusData.msg`, `LowpassData.msg`, and `EnableImuTrigger.srv` |
| [rm_common](src/rm_common) | Math utilities, 2nd-order Butterworth low-pass filter (`LowpassFilter` / `LowpassFilterNode`), and complementary IMU filter |
| [rm_dbus](src/rm_dbus) | DJI DR16/DBUS serial driver (`100000 8E1`) and `rm_dbus_node` publisher |
| [rm_hw](src/rm_hw) | Pure CAN protocol codecs, `SocketCAN` receiver thread, `CanBus`, and sysfs `GpioManager` |
| [rm_hardware_interface](src/rm_hardware_interface) | `ros2_control` `SystemInterface` plugin wrapping `rm_hw` for joints, IMUs, ToF sensors, and GPIOs |

## Hardware & Interface Overview

Supported hardware and protocols:

- **RoboMaster motors (`rm_3508`, `rm_6020`, `rm_2006`)**: Feedback on `0x201`–`0x208` with 8192-count multi-turn tracking and velocity low-pass filtering; big-endian current commands on `0x200` / `0x1FF` clamped per [actuator_coefficient.yaml](src/rm_hw/config/actuator_coefficient.yaml).
- **MIT Cheetah actuators**: Feedback on `0x000` (motor ID in byte 0) and packed 8-byte position/velocity/torque frames.
- **CAN IMU & ToF sensors**: Little-endian gyro/accelerometer frames with 11-bit signed temperature and camera trigger bits fed into a complementary attitude filter; ToF distance and signal strength decoding.
- **Sysfs GPIO**: Digital input/output via `/sys/class/gpio`.
- **DJI DR16/DBUS**: `100000` baud `8E1` serial link unpacked into normalized sticks, switches, mouse, keyboard flags, and wheel on `/dbus_data`.

`rm_hardware_interface` maps the upstream ROS 1 `RobotHW` design onto ROS 2 `hardware_interface::SystemInterface`, replacing `XmlRpc` configuration with URDF `<ros2_control>` parameters:

- **Exported state interfaces**: Joint `position`, `velocity`, `effort`; IMU `orientation.{x,y,z,w}`, `angular_velocity.{x,y,z}`, `linear_acceleration.{x,y,z}`, `temperature`; ToF `distance`, `strength`; GPIO `state`.
- **Exported command interfaces**: Joint `effort` (plus `position` / `velocity` when declared in URDF) and output GPIO `command`.
- **Fault handling & telemetry**: Actuators are marked halted when feedback age exceeds `0.1 s` or temperature exceeds `99 °C` (skipping TX updates and clearing velocity/effort state). Joint commands reset each cycle, `on_deactivate()` sends zero-effort frames, `/actuator_states` publishes at 100 Hz, and `/enable_imu_trigger` toggles IMU trigger frames over CAN.

## Build & Run (ROS 2 Humble)

```bash
export ROS_DISTRO=humble
source /opt/ros/${ROS_DISTRO}/setup.bash

git clone https://github.com/jinfengw03/rm_control_fix.git
cd rm_control_fix

rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

Bring up SocketCAN (1 Mbps) before launching against physical actuators:

```bash
sudo ip link set can0 up type can bitrate 1000000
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
