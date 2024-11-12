/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>

#include "rm_common/filters/imu_filter_base.hpp"
#include "rm_common/filters/lowpass_filter.hpp"
#include "rm_hw/hardware_interface/can_protocol.hpp"

namespace rm_hw
{
struct ActData
{
  std::string name;
  std::string type;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  uint64_t seq{0};
  bool halted{false};
  bool need_calibration{false};
  bool calibrated{false};
  bool calibration_reading{false};
  uint16_t q_raw{0};
  int16_t qd_raw{0};
  uint8_t temp{0};
  int64_t q_circle{0};
  uint16_t q_last{0};
  double frequency{0.0};
  double pos{0.0};
  double vel{0.0};
  double effort{0.0};
  double cmd_pos{0.0};
  double cmd_vel{0.0};
  double cmd_effort{0.0};
  double exe_effort{0.0};
  double offset{0.0};
  LowpassFilter * lp_filter{nullptr};
};

struct ImuData
{
  rclcpp::Time time_stamp{0, 0, RCL_ROS_TIME};
  std::string imu_name;
  double ori[4]{0.0, 0.0, 0.0, 1.0};
  double angular_vel[3]{0.0, 0.0, 0.0};
  double linear_acc[3]{0.0, 0.0, 0.0};
  double angular_vel_offset[3]{0.0, 0.0, 0.0};
  double ori_cov[9]{0.0};
  double angular_vel_cov[9]{0.0};
  double linear_acc_cov[9]{0.0};
  double temperature{0.0};
  double angular_vel_coeff{0.0};
  double accel_coeff{0.0};
  double temp_coeff{0.0};
  double temp_offset{0.0};
  bool accel_updated{false};
  bool gyro_updated{false};
  bool camera_trigger{false};
  bool enabled_trigger{false};
  rm_common::ImuFilterBase * imu_filter{nullptr};
};

struct TofData
{
  double strength{0.0};
  double distance{0.0};
};

struct CanDataPtr
{
  std::unordered_map<std::string, ActCoeff> * type2act_coeffs_{nullptr};
  std::unordered_map<int, ActData> * id2act_data_{nullptr};
  std::unordered_map<int, ImuData> * id2imu_data_{nullptr};
  std::unordered_map<int, TofData> * id2tof_data_{nullptr};
};
}  // namespace rm_hw
