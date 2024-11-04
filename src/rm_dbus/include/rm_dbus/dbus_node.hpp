/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rm_msgs/msg/dbus_data.hpp>

#include "rm_dbus/dbus.hpp"

class DBusNode : public rclcpp::Node
{
public:
  explicit DBusNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  void run();

private:
  rclcpp::Publisher<rm_msgs::msg::DbusData>::SharedPtr dbus_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string serial_port_;
  rm_msgs::msg::DbusData dbus_cmd_{};
  DBus dbus_{};
  bool initialized_{false};
};
