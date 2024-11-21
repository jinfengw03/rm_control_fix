// Copyright (c) 2024, Jinfeng Wang
// Copyright (c) 2024, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef RM_HARDWARE_INTERFACE__RM_HARDWARE_INTERFACE_HPP_
#define RM_HARDWARE_INTERFACE__RM_HARDWARE_INTERFACE_HPP_

#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.h"
#include "rm_common/filters/imu_complementary_filter.hpp"
#include "rm_common/filters/lowpass_filter.hpp"
#include "rm_hardware_interface/config_parser.hpp"
#include "rm_hardware_interface/visibility_control.h"
#include "rm_hw/hardware_interface/can_bus.hpp"
#include "rm_hw/hardware_interface/gpio_manager.hpp"
#include "rm_msgs/msg/actuator_state.hpp"
#include "rm_msgs/srv/enable_imu_trigger.hpp"

namespace rm_hardware_interface
{
class RMHardwareInterface : public hardware_interface::SystemInterface
{
public:
  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  ~RMHardwareInterface() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct ImuStateBuffer
  {
    std::string name;
    std::string bus;
    int can_id{0};
    double ori[4]{0.0, 0.0, 0.0, 1.0};
    double angular_vel[3]{0.0, 0.0, 0.0};
    double linear_acc[3]{0.0, 0.0, 0.0};
    double temperature{0.0};
  };

  struct TofStateBuffer
  {
    std::string name;
    std::string bus;
    int can_id{0};
    double distance{0.0};
    double strength{0.0};
  };

  void publishActuatorState(const rclcpp::Time & time);
  void handleEnableImuTrigger(
    const std::shared_ptr<rm_msgs::srv::EnableImuTrigger::Request> request,
    std::shared_ptr<rm_msgs::srv::EnableImuTrigger::Response> response);
  void stopHelperNode();

  // Parsed URDF hardware specs
  std::vector<std::string> can_bus_names_;
  int thread_priority_{0};
  bool mock_mode_{false};
  std::vector<ActuatorSpec> actuator_specs_;
  std::vector<ImuSpec> imu_specs_;
  std::vector<TofSpec> tof_specs_;
  std::vector<GpioSpec> gpio_specs_;

  // ros2_control state/command buffers
  std::vector<double> joint_state_pos_;
  std::vector<double> joint_state_vel_;
  std::vector<double> joint_state_eff_;
  std::vector<double> joint_cmd_pos_;
  std::vector<double> joint_cmd_vel_;
  std::vector<double> joint_cmd_eff_;
  std::vector<ImuStateBuffer> imu_states_;
  std::vector<TofStateBuffer> tof_states_;
  std::vector<double> gpio_states_;
  std::vector<double> gpio_commands_;
  std::deque<bool> gpio_state_bools_;
  std::deque<bool> gpio_command_bools_;

  // rm_hw data stores & drivers
  std::unordered_map<std::string, rm_hw::ActCoeff> type2act_coeffs_;
  std::unordered_map<std::string, std::unordered_map<int, rm_hw::ActData>> bus_id2act_data_;
  std::unordered_map<std::string, std::unordered_map<int, rm_hw::ImuData>> bus_id2imu_data_;
  std::unordered_map<std::string, std::unordered_map<int, rm_hw::TofData>> bus_id2tof_data_;
  std::vector<std::unique_ptr<LowpassFilter>> lp_filters_;
  std::vector<std::unique_ptr<rm_common::ImuComplementaryFilter>> imu_filters_;
  std::vector<std::unique_ptr<rm_hw::CanBus>> can_buses_;
  std::unique_ptr<rm_hw::GpioManager> gpio_manager_;

  // Auxiliary ROS 2 node for ActuatorState telemetry & EnableImuTrigger service
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;
  rclcpp::Publisher<rm_msgs::msg::ActuatorState>::SharedPtr actuator_state_raw_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::msg::ActuatorState>>
  actuator_state_pub_;
  rclcpp::Service<rm_msgs::srv::EnableImuTrigger>::SharedPtr enable_imu_trigger_srv_;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Logger logger_{rclcpp::get_logger("rm_hardware_interface")};
};

}  // namespace rm_hardware_interface

#endif  // RM_HARDWARE_INTERFACE__RM_HARDWARE_INTERFACE_HPP_
