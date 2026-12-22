/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_hw/hardware_interface/gpio_manager.hpp"

#include <utility>

namespace rm_hw
{
GpioManager::GpioManager(rclcpp::Logger logger, std::string sysfs_root)
: logger_(std::move(logger)), sysfs_root_(std::move(sysfs_root))
{
}

void GpioManager::setGpioDirection(const GpioData & gpio_data)
{
  if (!setSysfsGpioDirection(gpio_data.pin, gpio_data.type, sysfs_root_)) {
    RCLCPP_ERROR(
      logger_, "Failed to set direction of gpio[%d] under %s",
      gpio_data.pin, sysfs_root_.c_str());
  }
}

void GpioManager::readGpio()
{
  for (auto & gpio : gpio_states_) {
    if (gpio.type != GpioType::INPUT || gpio.value == nullptr) {
      continue;
    }
    bool value = false;
    if (!readSysfsGpioValue(gpio.pin, value, sysfs_root_)) {
      RCLCPP_ERROR(logger_, "Failed to read gpio[%d]/value", gpio.pin);
      continue;
    }
    *gpio.value = value;
  }
}

void GpioManager::writeGpio()
{
  for (const auto & gpio : gpio_commands_) {
    if (gpio.value == nullptr) {
      continue;
    }
    if (!writeSysfsGpioValue(gpio.pin, *gpio.value, sysfs_root_)) {
      RCLCPP_ERROR(logger_, "Failed to write gpio[%d]/value", gpio.pin);
    }
  }
}
}  // namespace rm_hw
