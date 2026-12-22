/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_dbus/dbus_node.hpp"

#include <chrono>
#include <functional>

DBusNode::DBusNode(const rclcpp::NodeOptions & options)
: Node("rm_dbus", options)
{
  serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/usbDbus");
  const double publish_rate = this->declare_parameter<double>("publish_rate", 60.0);

  dbus_pub_ = this->create_publisher<rm_msgs::msg::DbusData>("dbus_data", 1);
  initialized_ = dbus_.init(serial_port_.c_str());
  if (!initialized_) {
    RCLCPP_ERROR(
      this->get_logger(),
      "DBus serial port '%s' failed to open; node will continue retrying on timer ticks.",
      serial_port_.c_str());
  }

  const double safe_rate = (publish_rate > 0.0) ? publish_rate : 60.0;
  const auto period = std::chrono::duration<double>(1.0 / safe_rate);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&DBusNode::run, this));
}

void DBusNode::run()
{
  if (!initialized_) {
    initialized_ = dbus_.init(serial_port_.c_str());
    if (!initialized_) {
      return;
    }
  }

  dbus_.read();
  if (dbus_.isUpdated()) {
    dbus_.getData(dbus_cmd_);
    dbus_cmd_.stamp = this->now();
    dbus_pub_->publish(dbus_cmd_);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DBusNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
