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

#include "rm_hardware_interface/rm_hardware_interface.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rm_hw/hardware_interface/can_protocol.hpp"

namespace rm_hardware_interface
{
RMHardwareInterface::~RMHardwareInterface()
{
  stopHelperNode();
}

void RMHardwareInterface::stopHelperNode()
{
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
  executor_.reset();
  enable_imu_trigger_srv_.reset();
  actuator_state_pub_.reset();
  actuator_state_raw_pub_.reset();
  node_.reset();
}

hardware_interface::CallbackReturn RMHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  logger_ = rclcpp::get_logger("rm_hardware_interface." + info_.name);
  type2act_coeffs_ = rm_hw::defaultActuatorCoeffs();

  mock_mode_ = parseBoolParam(info_.hardware_parameters, "mock_mode", false);
  if (!parseIntParam(info_.hardware_parameters, "thread_priority", 0, thread_priority_)) {
    RCLCPP_ERROR(logger_, "Invalid 'thread_priority' hardware parameter.");
    return CallbackReturn::ERROR;
  }

  auto buses_it = info_.hardware_parameters.find("can_buses");
  if (buses_it != info_.hardware_parameters.end()) {
    can_bus_names_ = splitCsv(buses_it->second);
  }

  actuator_specs_.clear();
  imu_specs_.clear();
  tof_specs_.clear();
  gpio_specs_.clear();

  for (const auto & joint : info_.joints) {
    ActuatorSpec spec{};
    std::string err;
    if (!parseActuatorSpec(joint.name, joint.parameters, spec, err)) {
      if (mock_mode_) {
        spec.name = joint.name;
        spec.bus = "mock0";
        spec.can_id = 0x201 + static_cast<int>(actuator_specs_.size());
        spec.type = "rm_3508";
      } else {
        RCLCPP_ERROR(logger_, "%s", err.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (type2act_coeffs_.find(spec.type) == type2act_coeffs_.end()) {
      RCLCPP_ERROR(
        logger_, "Unsupported actuator type '%s' for joint '%s'.",
        spec.type.c_str(), joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    actuator_specs_.push_back(spec);
  }

  for (const auto & sensor : info_.sensors) {
    auto st_it = sensor.parameters.find("sensor_type");
    const std::string sensor_type = (st_it != sensor.parameters.end()) ? st_it->second : "imu";
    std::string err;
    if (sensor_type == "imu") {
      ImuSpec spec{};
      if (!parseImuSpec(sensor.name, sensor.parameters, spec, err)) {
        RCLCPP_ERROR(logger_, "%s", err.c_str());
        return CallbackReturn::ERROR;
      }
      imu_specs_.push_back(spec);
    } else if (sensor_type == "tof") {
      TofSpec spec{};
      if (!parseTofSpec(sensor.name, sensor.parameters, spec, err)) {
        RCLCPP_ERROR(logger_, "%s", err.c_str());
        return CallbackReturn::ERROR;
      }
      tof_specs_.push_back(spec);
    } else {
      RCLCPP_ERROR(
        logger_, "Unknown sensor_type '%s' for sensor '%s'.",
        sensor_type.c_str(), sensor.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  for (const auto & gpio : info_.gpios) {
    GpioSpec spec{};
    std::string err;
    if (!parseGpioSpec(gpio.name, gpio.parameters, spec, err)) {
      RCLCPP_ERROR(logger_, "%s", err.c_str());
      return CallbackReturn::ERROR;
    }
    gpio_specs_.push_back(spec);
  }

  const size_t n_joints = info_.joints.size();
  joint_state_pos_.assign(n_joints, 0.0);
  joint_state_vel_.assign(n_joints, 0.0);
  joint_state_eff_.assign(n_joints, 0.0);
  joint_cmd_pos_.assign(n_joints, 0.0);
  joint_cmd_vel_.assign(n_joints, 0.0);
  joint_cmd_eff_.assign(n_joints, 0.0);

  imu_states_.clear();
  for (const auto & spec : imu_specs_) {
    ImuStateBuffer buf{};
    buf.name = spec.name;
    buf.bus = spec.bus;
    buf.can_id = spec.can_id;
    imu_states_.push_back(buf);
  }

  tof_states_.clear();
  for (const auto & spec : tof_specs_) {
    TofStateBuffer buf{};
    buf.name = spec.name;
    buf.bus = spec.bus;
    buf.can_id = spec.can_id;
    tof_states_.push_back(buf);
  }

  const size_t n_gpios = info_.gpios.size();
  gpio_states_.assign(n_gpios, 0.0);
  gpio_commands_.assign(n_gpios, 0.0);
  gpio_state_bools_.assign(n_gpios, false);
  gpio_command_bools_.assign(n_gpios, false);

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RMHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stopHelperNode();
  can_buses_.clear();
  bus_id2act_data_.clear();
  bus_id2imu_data_.clear();
  bus_id2tof_data_.clear();
  lp_filters_.clear();
  imu_filters_.clear();

  gpio_manager_ = std::make_unique<rm_hw::GpioManager>(logger_);

  for (const auto & spec : actuator_specs_) {
    auto lp = std::make_unique<LowpassFilter>(spec.lp_cutoff_frequency);
    rm_hw::ActData act{};
    act.name = spec.name;
    act.type = spec.type;
    act.offset = spec.offset;
    act.need_calibration = spec.need_calibration;
    act.lp_filter = lp.get();
    lp_filters_.push_back(std::move(lp));
    bus_id2act_data_[spec.bus][spec.can_id] = act;
  }

  for (const auto & spec : imu_specs_) {
    auto filter = std::make_unique<rm_common::ImuComplementaryFilter>();
    rm_common::ImuFilterConfig cfg{};
    cfg.frame_id = spec.frame_id;
    cfg.gain_acc = spec.gain_acc;
    cfg.bias_alpha = spec.bias_alpha;
    cfg.do_bias_estimation = spec.do_bias_estimation;
    cfg.do_adaptive_gain = spec.do_adaptive_gain;
    filter->init(cfg, spec.name);

    rm_hw::ImuData imu{};
    imu.imu_name = spec.name;
    imu.angular_vel_coeff = spec.angular_vel_coeff;
    imu.accel_coeff = spec.accel_coeff;
    imu.temp_coeff = spec.temp_coeff;
    imu.temp_offset = spec.temp_offset;
    imu.imu_filter = filter.get();
    imu_filters_.push_back(std::move(filter));
    bus_id2imu_data_[spec.bus][spec.can_id] = imu;
  }

  for (const auto & spec : tof_specs_) {
    bus_id2tof_data_[spec.bus][spec.can_id] = rm_hw::TofData{};
  }

  for (size_t i = 0; i < gpio_specs_.size(); ++i) {
    const auto & spec = gpio_specs_[i];
    rm_hw::GpioData gd{};
    gd.name = spec.name;
    gd.pin = spec.pin;
    gd.type = spec.is_output ? rm_hw::GpioType::OUTPUT : rm_hw::GpioType::INPUT;
    if (spec.is_output) {
      gd.value = &gpio_command_bools_[i];
      gpio_manager_->gpio_commands_.push_back(gd);
    } else {
      gd.value = &gpio_state_bools_[i];
      gpio_manager_->gpio_states_.push_back(gd);
    }
    if (!mock_mode_) {
      gpio_manager_->setGpioDirection(gd);
    }
  }

  if (!mock_mode_) {
    if (can_bus_names_.empty()) {
      for (const auto & kv : bus_id2act_data_) {
        can_bus_names_.push_back(kv.first);
      }
      for (const auto & kv : bus_id2imu_data_) {
        if (std::find(can_bus_names_.begin(), can_bus_names_.end(), kv.first) ==
          can_bus_names_.end())
        {
          can_bus_names_.push_back(kv.first);
        }
      }
      for (const auto & kv : bus_id2tof_data_) {
        if (std::find(can_bus_names_.begin(), can_bus_names_.end(), kv.first) ==
          can_bus_names_.end())
        {
          can_bus_names_.push_back(kv.first);
        }
      }
    }

    auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    for (const auto & bus_name : can_bus_names_) {
      rm_hw::CanDataPtr data_ptr{};
      data_ptr.type2act_coeffs_ = &type2act_coeffs_;
      data_ptr.id2act_data_ = &bus_id2act_data_[bus_name];
      data_ptr.id2imu_data_ = &bus_id2imu_data_[bus_name];
      data_ptr.id2tof_data_ = &bus_id2tof_data_[bus_name];
      can_buses_.push_back(
        std::make_unique<rm_hw::CanBus>(bus_name, data_ptr, thread_priority_, clock));
    }

    node_ = std::make_shared<rclcpp::Node>("rm_hardware_interface_" + info_.name);
    actuator_state_raw_pub_ =
      node_->create_publisher<rm_msgs::msg::ActuatorState>("actuator_states", 10);
    actuator_state_pub_ =
      std::make_shared<realtime_tools::RealtimePublisher<rm_msgs::msg::ActuatorState>>(
      actuator_state_raw_pub_);
    enable_imu_trigger_srv_ = node_->create_service<rm_msgs::srv::EnableImuTrigger>(
      "enable_imu_trigger",
      std::bind(
        &RMHardwareInterface::handleEnableImuTrigger, this,
        std::placeholders::_1, std::placeholders::_2));

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_thread_ = std::thread([this]() {executor_->spin();});
  }

  RCLCPP_INFO(
    logger_,
    "Configured %s (joints=%zu, imus=%zu, tofs=%zu, gpios=%zu, mock_mode=%s)",
    info_.name.c_str(), actuator_specs_.size(), imu_specs_.size(),
    tof_specs_.size(), gpio_specs_.size(), mock_mode_ ? "true" : "false");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RMHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stopHelperNode();
  can_buses_.clear();
  gpio_manager_.reset();
  lp_filters_.clear();
  imu_filters_.clear();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RMHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joint_state_pos_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joint_state_vel_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joint_state_eff_[i]);
  }

  for (size_t i = 0; i < imu_states_.size(); ++i) {
    auto & imu = imu_states_[i];
    state_interfaces.emplace_back(imu.name, "orientation.x", &imu.ori[0]);
    state_interfaces.emplace_back(imu.name, "orientation.y", &imu.ori[1]);
    state_interfaces.emplace_back(imu.name, "orientation.z", &imu.ori[2]);
    state_interfaces.emplace_back(imu.name, "orientation.w", &imu.ori[3]);
    state_interfaces.emplace_back(imu.name, "angular_velocity.x", &imu.angular_vel[0]);
    state_interfaces.emplace_back(imu.name, "angular_velocity.y", &imu.angular_vel[1]);
    state_interfaces.emplace_back(imu.name, "angular_velocity.z", &imu.angular_vel[2]);
    state_interfaces.emplace_back(imu.name, "linear_acceleration.x", &imu.linear_acc[0]);
    state_interfaces.emplace_back(imu.name, "linear_acceleration.y", &imu.linear_acc[1]);
    state_interfaces.emplace_back(imu.name, "linear_acceleration.z", &imu.linear_acc[2]);
    state_interfaces.emplace_back(imu.name, "temperature", &imu.temperature);
  }

  for (size_t i = 0; i < tof_states_.size(); ++i) {
    auto & tof = tof_states_[i];
    state_interfaces.emplace_back(tof.name, "distance", &tof.distance);
    state_interfaces.emplace_back(tof.name, "strength", &tof.strength);
  }

  for (size_t i = 0; i < info_.gpios.size(); ++i) {
    state_interfaces.emplace_back(info_.gpios[i].name, "state", &gpio_states_[i]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RMHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    for (const auto & cif : info_.joints[i].command_interfaces) {
      if (cif.name == hardware_interface::HW_IF_EFFORT) {
        command_interfaces.emplace_back(
          info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joint_cmd_eff_[i]);
      } else if (cif.name == hardware_interface::HW_IF_POSITION) {
        command_interfaces.emplace_back(
          info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joint_cmd_pos_[i]);
      } else if (cif.name == hardware_interface::HW_IF_VELOCITY) {
        command_interfaces.emplace_back(
          info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joint_cmd_vel_[i]);
      }
    }
  }

  for (size_t i = 0; i < info_.gpios.size(); ++i) {
    if (i < gpio_specs_.size() && gpio_specs_[i].is_output) {
      command_interfaces.emplace_back(info_.gpios[i].name, "command", &gpio_commands_[i]);
    }
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn RMHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  std::fill(joint_cmd_pos_.begin(), joint_cmd_pos_.end(), 0.0);
  std::fill(joint_cmd_vel_.begin(), joint_cmd_vel_.end(), 0.0);
  std::fill(joint_cmd_eff_.begin(), joint_cmd_eff_.end(), 0.0);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RMHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  std::fill(joint_cmd_eff_.begin(), joint_cmd_eff_.end(), 0.0);
  for (auto & bus_kv : bus_id2act_data_) {
    for (auto & act_kv : bus_kv.second) {
      act_kv.second.cmd_effort = 0.0;
      act_kv.second.exe_effort = 0.0;
    }
  }
  for (auto & bus : can_buses_) {
    bus->write();
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type RMHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (mock_mode_) {
    for (size_t i = 0; i < joint_state_eff_.size(); ++i) {
      joint_state_eff_[i] = joint_cmd_eff_[i];
    }
    for (size_t i = 0; i < gpio_specs_.size(); ++i) {
      if (gpio_specs_[i].is_output) {
        gpio_states_[i] = gpio_commands_[i];
      }
    }
    return hardware_interface::return_type::OK;
  }

  for (auto & bus : can_buses_) {
    bus->read(time);
  }

  for (size_t i = 0; i < actuator_specs_.size(); ++i) {
    const auto & spec = actuator_specs_[i];
    auto & act = bus_id2act_data_[spec.bus][spec.can_id];
    const double age_sec = (act.seq > 0) ? (time - act.stamp).seconds() : 0.0;
    act.halted = isActuatorHalted(age_sec, act.temp);
    if (act.halted) {
      act.seq = 0;
      act.vel = 0.0;
      act.effort = 0.0;
      act.calibrated = false;
    }
    joint_state_pos_[i] = act.pos;
    joint_state_vel_[i] = act.vel;
    joint_state_eff_[i] = act.effort;
    // Reset command each cycle to avoid stale effort if no controller is active
    joint_cmd_eff_[i] = 0.0;
  }

  for (auto & imu_buf : imu_states_) {
    const auto & imu = bus_id2imu_data_[imu_buf.bus][imu_buf.can_id];
    std::copy(std::begin(imu.ori), std::end(imu.ori), std::begin(imu_buf.ori));
    std::copy(
      std::begin(imu.angular_vel), std::end(imu.angular_vel), std::begin(imu_buf.angular_vel));
    std::copy(
      std::begin(imu.linear_acc), std::end(imu.linear_acc), std::begin(imu_buf.linear_acc));
    imu_buf.temperature = imu.temperature;
  }

  for (auto & tof_buf : tof_states_) {
    const auto & tof = bus_id2tof_data_[tof_buf.bus][tof_buf.can_id];
    tof_buf.distance = tof.distance;
    tof_buf.strength = tof.strength;
  }

  if (gpio_manager_) {
    gpio_manager_->readGpio();
    for (size_t i = 0; i < gpio_specs_.size(); ++i) {
      if (!gpio_specs_[i].is_output) {
        gpio_states_[i] = gpio_state_bools_[i] ? 1.0 : 0.0;
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RMHardwareInterface::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (mock_mode_) {
    return hardware_interface::return_type::OK;
  }

  for (size_t i = 0; i < actuator_specs_.size(); ++i) {
    const auto & spec = actuator_specs_[i];
    auto & act = bus_id2act_data_[spec.bus][spec.can_id];
    act.cmd_pos = joint_cmd_pos_[i];
    act.cmd_vel = joint_cmd_vel_[i];
    act.cmd_effort = joint_cmd_eff_[i];
    act.exe_effort = joint_cmd_eff_[i];
  }

  for (auto & bus : can_buses_) {
    bus->write();
  }

  if (gpio_manager_) {
    for (size_t i = 0; i < gpio_specs_.size(); ++i) {
      if (gpio_specs_[i].is_output) {
        gpio_command_bools_[i] = (gpio_commands_[i] >= 0.5);
        gpio_states_[i] = gpio_command_bools_[i] ? 1.0 : 0.0;
      }
    }
    gpio_manager_->writeGpio();
  }

  publishActuatorState(time);
  return hardware_interface::return_type::OK;
}

void RMHardwareInterface::publishActuatorState(const rclcpp::Time & time)
{
  if (!actuator_state_pub_ || actuator_specs_.empty()) {
    return;
  }
  if ((time - last_publish_time_).seconds() < 0.01) {
    return;
  }
  if (!actuator_state_pub_->trylock()) {
    return;
  }

  auto & msg = actuator_state_pub_->msg_;
  msg.stamp.clear();
  msg.name.clear();
  msg.type.clear();
  msg.bus.clear();
  msg.id.clear();
  msg.halted.clear();
  msg.need_calibration.clear();
  msg.calibrated.clear();
  msg.calibration_reading.clear();
  msg.position_raw.clear();
  msg.velocity_raw.clear();
  msg.temperature.clear();
  msg.circle.clear();
  msg.last_position_raw.clear();
  msg.frequency.clear();
  msg.position.clear();
  msg.velocity.clear();
  msg.effort.clear();
  msg.commanded_effort.clear();
  msg.executed_effort.clear();
  msg.offset.clear();

  for (const auto & bus_kv : bus_id2act_data_) {
    for (const auto & act_kv : bus_kv.second) {
      const auto & act = act_kv.second;
      msg.stamp.push_back(act.stamp);
      msg.name.push_back(act.name);
      msg.type.push_back(act.type);
      msg.bus.push_back(bus_kv.first);
      msg.id.push_back(act_kv.first);
      msg.halted.push_back(act.halted);
      msg.need_calibration.push_back(act.need_calibration);
      msg.calibrated.push_back(act.calibrated);
      msg.calibration_reading.push_back(act.calibration_reading);
      msg.position_raw.push_back(act.q_raw);
      msg.velocity_raw.push_back(act.qd_raw);
      msg.temperature.push_back(act.temp);
      msg.circle.push_back(act.q_circle);
      msg.last_position_raw.push_back(act.q_last);
      msg.frequency.push_back(act.frequency);
      msg.position.push_back(act.pos);
      msg.velocity.push_back(act.vel);
      msg.effort.push_back(act.effort);
      msg.commanded_effort.push_back(act.cmd_effort);
      msg.executed_effort.push_back(act.exe_effort);
      msg.offset.push_back(act.offset);
    }
  }

  actuator_state_pub_->unlockAndPublish();
  last_publish_time_ = time;
}

void RMHardwareInterface::handleEnableImuTrigger(
  const std::shared_ptr<rm_msgs::srv::EnableImuTrigger::Request> request,
  std::shared_ptr<rm_msgs::srv::EnableImuTrigger::Response> response)
{
  for (const auto & bus_kv : bus_id2imu_data_) {
    for (const auto & imu_kv : bus_kv.second) {
      if (imu_kv.second.imu_name == request->imu_name) {
        can_frame frame{};
        frame.can_id = static_cast<canid_t>(imu_kv.first + 2);
        frame.can_dlc = 1;
        frame.data[0] = request->enable_trigger ? 1u : 0u;
        for (auto & bus : can_buses_) {
          if (bus->bus_name_ == bus_kv.first) {
            bus->write(&frame);
            response->is_success = true;
            return;
          }
        }
      }
    }
  }
  response->is_success = false;
}

}  // namespace rm_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  rm_hardware_interface::RMHardwareInterface, hardware_interface::SystemInterface)
