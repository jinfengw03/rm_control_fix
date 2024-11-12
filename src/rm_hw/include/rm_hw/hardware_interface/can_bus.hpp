/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rm_hw/hardware_interface/socketcan.hpp"
#include "rm_hw/hardware_interface/types.hpp"

namespace rm_hw
{
struct CanFrameStamp
{
  can_frame frame{};
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
};

class CanBus
{
public:
  CanBus(
    const std::string & bus_name,
    CanDataPtr data_ptr,
    int thread_priority,
    rclcpp::Clock::SharedPtr clock);

  void read(const rclcpp::Time & time);
  void write();
  void write(can_frame * frame);

  const std::string bus_name_;

private:
  void frameCallback(const can_frame & frame);

  // Loggers and clock declared before socket_can_ so initialization order is well-defined.
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger can_bus_logger_;
  rclcpp::Logger socket_can_logger_;

  can::SocketCAN socket_can_;
  CanDataPtr data_ptr_;
  std::vector<CanFrameStamp> read_buffer_;

  can_frame rm_frame0_{};  // for id 0x201~0x204
  can_frame rm_frame1_{};  // for id 0x205~0x208

  mutable std::mutex mutex_;
};
}  // namespace rm_hw
