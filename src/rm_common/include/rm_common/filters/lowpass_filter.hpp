/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.h>
#include <rm_msgs/msg/lowpass_data.hpp>

#include "rm_common/filters/lowpass_filter_core.hpp"

class LowpassFilter
{
public:
  explicit LowpassFilter(double cutoff_frequency);
  explicit LowpassFilter(
    double cutoff_frequency,
    const rclcpp::Node::SharedPtr & node,
    bool is_debug = false,
    const std::string & topic_name = "lowpass_filter");

  void input(double in);
  void input(double in, const rclcpp::Time & time_stamp);
  double output() const;
  void reset();

private:
  rm_common::LowpassFilterCore core_;
  bool is_debug_{false};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  rclcpp::Publisher<rm_msgs::msg::LowpassData>::SharedPtr publisher_{};
  std::shared_ptr<realtime_tools::RealtimePublisher<rm_msgs::msg::LowpassData>>
  realtime_publisher_{};
};

namespace rm_common
{
class LowpassFilterNode : public rclcpp::Node
{
public:
  explicit LowpassFilterNode(const rclcpp::NodeOptions & options);

  void input(double in);
  void input(double in, const rclcpp::Time & time_stamp);
  double output() const;
  void reset();

private:
  std::unique_ptr<LowpassFilter> filter_;
};
}  // namespace rm_common
