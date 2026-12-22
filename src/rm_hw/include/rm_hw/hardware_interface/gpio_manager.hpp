/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rm_hw/hardware_interface/gpio_sysfs.hpp"

namespace rm_hw
{
struct GpioData
{
  std::string name;
  GpioType type{GpioType::INPUT};
  int pin{0};
  bool * value{nullptr};
};

class GpioManager
{
public:
  explicit GpioManager(rclcpp::Logger logger, std::string sysfs_root = "/sys/class/gpio");
  ~GpioManager() = default;

  void setGpioDirection(const GpioData & gpio_data);
  void readGpio();
  void writeGpio();

  std::vector<GpioData> gpio_states_;
  std::vector<GpioData> gpio_commands_;

private:
  rclcpp::Logger logger_;
  std::string sysfs_root_;
};
}  // namespace rm_hw
