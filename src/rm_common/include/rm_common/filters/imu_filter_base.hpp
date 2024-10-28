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
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

namespace rm_common
{
struct ImuFilterConfig
{
  std::string frame_id{"imu_link"};
  bool use_mag{false};
  double gain_acc{0.01};
  double gain_mag{0.01};
  bool do_bias_estimation{false};
  double bias_alpha{0.01};
  bool do_adaptive_gain{true};
};

class ImuFilterBase
{
public:
  virtual ~ImuFilterBase() = default;

  bool init(
    const ImuFilterConfig & config,
    const std::string & name,
    const rclcpp::Node::SharedPtr & node = nullptr);

  void update(
    const rclcpp::Time & time,
    const double * accel,
    const double * omega,
    double * ori,
    const double * accel_cov,
    const double * omega_cov,
    const double * ori_cov,
    double temp,
    bool camera_trigger);

  virtual void getOrientation(double & q0, double & q1, double & q2, double & q3) const = 0;

protected:
  virtual bool initFilter(const ImuFilterConfig & config) = 0;
  virtual void resetFilter() = 0;
  virtual void filterUpdate(
    double ax, double ay, double az,
    double wx, double wy, double wz,
    double dt) = 0;

  rclcpp::Time last_update_{0, 0, RCL_ROS_TIME};
  bool initialized_filter_{false};
  std::string frame_id_;
  rclcpp::Logger logger_{rclcpp::get_logger("imu_filter")};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_data_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr imu_temp_pub_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr trigger_time_pub_;
  sensor_msgs::msg::Imu imu_pub_data_;
  sensor_msgs::msg::Temperature temp_pub_data_;
  sensor_msgs::msg::TimeReference trigger_time_pub_data_;
};
}  // namespace rm_common
