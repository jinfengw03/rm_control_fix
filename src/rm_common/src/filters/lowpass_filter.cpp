/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_common/filters/lowpass_filter.hpp"

#include <rclcpp_components/register_node_macro.hpp>

LowpassFilter::LowpassFilter(double cutoff_frequency)
: core_(cutoff_frequency),
  is_debug_(false),
  clock_(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)),
  logger_(rclcpp::get_logger("lowpass_filter"))
{
}

LowpassFilter::LowpassFilter(
  double cutoff_frequency,
  const rclcpp::Node::SharedPtr & node,
  bool is_debug,
  const std::string & topic_name)
: core_(cutoff_frequency),
  is_debug_(is_debug && node != nullptr),
  clock_(node ? node->get_clock() : std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)),
  logger_(node ? node->get_logger() : rclcpp::get_logger("lowpass_filter"))
{
  if (is_debug_) {
    publisher_ = node->create_publisher<rm_msgs::msg::LowpassData>(topic_name, 10);
    realtime_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<rm_msgs::msg::LowpassData>>(publisher_);
  }
}

void LowpassFilter::input(double in, const rclcpp::Time & time_stamp)
{
  if (!core_.input(in, time_stamp.seconds())) {
    if (core_.lastDeltaTime() == 0.0 && time_stamp.nanoseconds() != 0) {
      RCLCPP_DEBUG(
        logger_,
        "Skipped sample (first sample or non-positive delta time) at %.6f s",
        time_stamp.seconds());
    }
    return;
  }

  if (is_debug_ && realtime_publisher_ && realtime_publisher_->trylock()) {
    realtime_publisher_->msg_.header.stamp = time_stamp;
    realtime_publisher_->msg_.real = core_.lastInput();
    realtime_publisher_->msg_.filtered = core_.output();
    realtime_publisher_->unlockAndPublish();
  }
}

void LowpassFilter::input(double in)
{
  input(in, clock_->now());
}

double LowpassFilter::output() const
{
  return core_.output();
}

void LowpassFilter::reset()
{
  core_.reset();
}

namespace rm_common
{
LowpassFilterNode::LowpassFilterNode(const rclcpp::NodeOptions & options)
: Node("lowpass_filter_node", options)
{
  const double cutoff_frequency = this->declare_parameter<double>("cutoff_frequency", -1.0);
  const bool is_debug = this->declare_parameter<bool>("is_debug", false);
  filter_ = std::make_unique<LowpassFilter>(
    cutoff_frequency,
    std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {}),
    is_debug);
}

void LowpassFilterNode::input(double in)
{
  filter_->input(in);
}

void LowpassFilterNode::input(double in, const rclcpp::Time & time_stamp)
{
  filter_->input(in, time_stamp);
}

double LowpassFilterNode::output() const
{
  return filter_->output();
}

void LowpassFilterNode::reset()
{
  filter_->reset();
}
}  // namespace rm_common

RCLCPP_COMPONENTS_REGISTER_NODE(rm_common::LowpassFilterNode)
