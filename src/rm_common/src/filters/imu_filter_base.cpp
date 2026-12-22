/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_common/filters/imu_filter_base.hpp"

namespace rm_common
{
bool ImuFilterBase::init(
  const ImuFilterConfig & config,
  const std::string & name,
  const rclcpp::Node::SharedPtr & node)
{
  frame_id_ = config.frame_id;
  if (!initFilter(config)) {
    return false;
  }
  if (node) {
    logger_ = node->get_logger();
    imu_data_pub_ = node->create_publisher<sensor_msgs::msg::Imu>(name + "/data", 100);
    imu_temp_pub_ =
      node->create_publisher<sensor_msgs::msg::Temperature>(name + "/temperature", 100);
    trigger_time_pub_ =
      node->create_publisher<sensor_msgs::msg::TimeReference>(name + "/trigger_time", 100);
  }
  initialized_filter_ = false;
  return true;
}

void ImuFilterBase::update(
  const rclcpp::Time & time,
  const double * accel,
  const double * omega,
  double * ori,
  const double * accel_cov,
  const double * omega_cov,
  const double * ori_cov,
  double temp,
  bool camera_trigger)
{
  if (!initialized_filter_) {
    initialized_filter_ = true;
    last_update_ = time;
    imu_pub_data_.header.frame_id = frame_id_;
    return;
  }

  const double dt = (time - last_update_).seconds();
  if (dt <= 0.0 || dt > 1.0) {
    if (dt < 0.0) {
      RCLCPP_WARN(logger_, "Negative delta time (%.6f s) detected. Resetting IMU filter.", dt);
    }
    resetFilter();
    last_update_ = time;
    return;
  }

  filterUpdate(accel[0], accel[1], accel[2], omega[0], omega[1], omega[2], dt);
  last_update_ = time;
  getOrientation(ori[3], ori[0], ori[1], ori[2]);

  if (camera_trigger && imu_data_pub_ && imu_temp_pub_ && trigger_time_pub_) {
    imu_pub_data_.header.stamp = time;
    imu_pub_data_.linear_acceleration.x = accel[0];
    imu_pub_data_.linear_acceleration.y = accel[1];
    imu_pub_data_.linear_acceleration.z = accel[2];
    imu_pub_data_.angular_velocity.x = omega[0];
    imu_pub_data_.angular_velocity.y = omega[1];
    imu_pub_data_.angular_velocity.z = omega[2];
    imu_pub_data_.orientation.x = ori[0];
    imu_pub_data_.orientation.y = ori[1];
    imu_pub_data_.orientation.z = ori[2];
    imu_pub_data_.orientation.w = ori[3];
    imu_pub_data_.orientation_covariance = {
      ori_cov[0], 0.0, 0.0, 0.0, ori_cov[4], 0.0, 0.0, 0.0, ori_cov[8]};
    imu_pub_data_.angular_velocity_covariance = {
      omega_cov[0], 0.0, 0.0, 0.0, omega_cov[4], 0.0, 0.0, 0.0, omega_cov[8]};
    imu_pub_data_.linear_acceleration_covariance = {
      accel_cov[0], 0.0, 0.0, 0.0, accel_cov[4], 0.0, 0.0, 0.0, accel_cov[8]};
    imu_data_pub_->publish(imu_pub_data_);

    trigger_time_pub_data_.header.stamp = time;
    trigger_time_pub_data_.time_ref = time;
    trigger_time_pub_->publish(trigger_time_pub_data_);

    temp_pub_data_.header.stamp = time;
    temp_pub_data_.temperature = temp;
    imu_temp_pub_->publish(temp_pub_data_);
  }
}
}  // namespace rm_common
