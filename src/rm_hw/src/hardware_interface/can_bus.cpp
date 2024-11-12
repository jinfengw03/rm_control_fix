/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_hw/hardware_interface/can_bus.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <functional>
#include <utility>

#include "rm_hw/hardware_interface/can_protocol.hpp"

namespace rm_hw
{
CanBus::CanBus(
  const std::string & bus_name,
  CanDataPtr data_ptr,
  int thread_priority,
  rclcpp::Clock::SharedPtr clock)
: bus_name_(bus_name),
  clock_(clock ? std::move(clock) : std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)),
  can_bus_logger_(rclcpp::get_logger("rm_hw.can_bus." + bus_name)),
  socket_can_logger_(rclcpp::get_logger("rm_hw.socketcan." + bus_name)),
  socket_can_(clock_, socket_can_logger_),
  data_ptr_(data_ptr)
{
  auto callback = [this](const can_frame & frame) {this->frameCallback(frame);};
  while (!socket_can_.open(bus_name, callback, thread_priority) && rclcpp::ok()) {
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  RCLCPP_INFO(can_bus_logger_, "CAN bus %s opened", bus_name.c_str());
  rm_frame0_.can_id = 0x200;
  rm_frame0_.can_dlc = 8;
  rm_frame1_.can_id = 0x1FF;
  rm_frame1_.can_dlc = 8;
}

void CanBus::read(const rclcpp::Time & /*time*/)
{
  std::lock_guard<std::mutex> guard(mutex_);

  if (data_ptr_.id2imu_data_ != nullptr) {
    for (auto & imu : *data_ptr_.id2imu_data_) {
      imu.second.gyro_updated = false;
      imu.second.accel_updated = false;
    }
  }

  for (const auto & frame_stamp : read_buffer_) {
    const can_frame & frame = frame_stamp.frame;

    // RoboMaster motor frame (0x201..0x208)
    if (data_ptr_.id2act_data_ != nullptr && data_ptr_.type2act_coeffs_ != nullptr) {
      auto act_it = data_ptr_.id2act_data_->find(static_cast<int>(frame.can_id));
      if (act_it != data_ptr_.id2act_data_->end()) {
        ActData & act_data = act_it->second;
        if (act_data.seq != 0 && (frame_stamp.stamp - act_data.stamp).seconds() < 0.0005) {
          continue;
        }
        auto coeff_it = data_ptr_.type2act_coeffs_->find(act_data.type);
        if (coeff_it != data_ptr_.type2act_coeffs_->end() &&
          act_data.type.find("rm") != std::string::npos)
        {
          RmMotorState st{
            act_data.seq, act_data.q_raw, act_data.qd_raw, act_data.temp,
            act_data.q_circle, act_data.q_last, act_data.offset,
            act_data.pos, act_data.vel, act_data.effort};
          decodeRmMotorFrame(frame.data, coeff_it->second, st);

          if (act_data.seq != 0) {
            const double dt = (frame_stamp.stamp - act_data.stamp).seconds();
            if (dt > 0.0) {
              act_data.frequency = 1.0 / dt;
            }
          }
          act_data.stamp = frame_stamp.stamp;
          act_data.seq = st.seq;
          act_data.q_raw = st.q_raw;
          act_data.qd_raw = st.qd_raw;
          act_data.temp = st.temp;
          act_data.q_circle = st.q_circle;
          act_data.q_last = st.q_last;
          act_data.pos = st.pos;
          act_data.vel = st.vel;
          act_data.effort = st.effort;

          if (act_data.lp_filter != nullptr) {
            act_data.lp_filter->input(act_data.vel, frame_stamp.stamp);
            act_data.vel = act_data.lp_filter->output();
          }
          continue;
        }
      }
    }

    // MIT Cheetah motor frame (CAN ID 0x000, motor ID in data[0])
    if (frame.can_id == 0x000u &&
      data_ptr_.id2act_data_ != nullptr && data_ptr_.type2act_coeffs_ != nullptr)
    {
      auto act_it = data_ptr_.id2act_data_->find(static_cast<int>(frame.data[0]));
      if (act_it != data_ptr_.id2act_data_->end()) {
        ActData & act_data = act_it->second;
        auto coeff_it = data_ptr_.type2act_coeffs_->find(act_data.type);
        if (coeff_it != data_ptr_.type2act_coeffs_->end() &&
          act_data.type.find("cheetah") != std::string::npos)
        {
          CheetahMotorState st{
            act_data.seq, act_data.q_raw, act_data.q_circle,
            act_data.offset, act_data.pos, act_data.vel, act_data.effort};
          decodeCheetahFrame(frame.data, coeff_it->second, st);

          if (act_data.seq != 0) {
            const double dt = (frame_stamp.stamp - act_data.stamp).seconds();
            if (dt > 0.0) {
              act_data.frequency = 1.0 / dt;
            }
          }
          act_data.stamp = frame_stamp.stamp;
          act_data.seq = st.seq;
          act_data.q_raw = st.q_raw;
          act_data.q_circle = st.q_circle;
          act_data.pos = st.pos;
          act_data.vel = st.vel;
          act_data.effort = st.effort;

          if (act_data.lp_filter != nullptr) {
            act_data.lp_filter->input(act_data.vel, frame_stamp.stamp);
            act_data.vel = act_data.lp_filter->output();
          }
          continue;
        }
      }
    }

    // IMU gyroscope frame (base CAN ID)
    if (data_ptr_.id2imu_data_ != nullptr) {
      auto gyro_it = data_ptr_.id2imu_data_->find(static_cast<int>(frame.can_id));
      if (gyro_it != data_ptr_.id2imu_data_->end()) {
        ImuData & imu_data = gyro_it->second;
        imu_data.gyro_updated = true;
        decodeImuGyroFrame(
          frame.data,
          imu_data.angular_vel_coeff,
          imu_data.angular_vel_offset,
          imu_data.temp_coeff,
          imu_data.temp_offset,
          imu_data.angular_vel,
          imu_data.temperature);
        imu_data.time_stamp = frame_stamp.stamp;
        continue;
      }

      // IMU accelerometer frame (base CAN ID + 1)
      auto accel_it = data_ptr_.id2imu_data_->find(static_cast<int>(frame.can_id) - 1);
      if (accel_it != data_ptr_.id2imu_data_->end()) {
        ImuData & imu_data = accel_it->second;
        imu_data.accel_updated = true;
        decodeImuAccelFrame(
          frame.data,
          imu_data.accel_coeff,
          imu_data.linear_acc,
          imu_data.camera_trigger,
          imu_data.enabled_trigger);
        imu_data.time_stamp = frame_stamp.stamp;
        if (imu_data.imu_filter != nullptr) {
          imu_data.imu_filter->update(
            frame_stamp.stamp,
            imu_data.linear_acc,
            imu_data.angular_vel,
            imu_data.ori,
            imu_data.linear_acc_cov,
            imu_data.angular_vel_cov,
            imu_data.ori_cov,
            imu_data.temperature,
            imu_data.camera_trigger && imu_data.enabled_trigger);
        }
        continue;
      }
    }

    // ToF sensor frame
    if (data_ptr_.id2tof_data_ != nullptr) {
      auto tof_it = data_ptr_.id2tof_data_->find(static_cast<int>(frame.can_id));
      if (tof_it != data_ptr_.id2tof_data_->end()) {
        TofData & tof_data = tof_it->second;
        decodeTofFrame(frame.data, tof_data.distance, tof_data.strength);
        continue;
      }
    }

    if (frame.can_id != 0x0u) {
      RCLCPP_ERROR_STREAM_ONCE(
        can_bus_logger_,
        "Cannot find defined device, id: 0x" << std::hex << frame.can_id <<
          " on bus: " << bus_name_);
    }
  }

  read_buffer_.clear();
}

void CanBus::write()
{
  if (data_ptr_.id2act_data_ == nullptr || data_ptr_.type2act_coeffs_ == nullptr) {
    return;
  }

  std::vector<RmMotorCommand> rm_cmds;
  for (auto & item : *data_ptr_.id2act_data_) {
    auto coeff_it = data_ptr_.type2act_coeffs_->find(item.second.type);
    if (coeff_it == data_ptr_.type2act_coeffs_->end()) {
      continue;
    }

    if (item.second.type.find("rm") != std::string::npos) {
      rm_cmds.push_back(RmMotorCommand{
        static_cast<uint32_t>(item.first),
        item.second.halted,
        item.second.exe_effort,
        coeff_it->second});
    } else if (item.second.type.find("cheetah") != std::string::npos) {
      if (item.second.halted) {
        continue;
      }
      can_frame frame{};
      frame.can_id = static_cast<canid_t>(item.first);
      frame.can_dlc = 8;
      std::array<uint8_t, 8> payload{};
      CheetahMotorCommand cmd{
        item.second.cmd_pos,
        item.second.cmd_vel,
        0.0,
        0.0,
        item.second.exe_effort};
      encodeCheetahFrame(cmd, coeff_it->second, payload);
      std::copy(payload.begin(), payload.end(), std::begin(frame.data));
      socket_can_.write(&frame);
    }
  }

  std::array<uint8_t, 8> frame0_data{};
  std::array<uint8_t, 8> frame1_data{};
  bool has_frame0 = false;
  bool has_frame1 = false;
  encodeRmMotorFrames(rm_cmds, frame0_data, has_frame0, frame1_data, has_frame1);

  if (has_frame0) {
    std::copy(frame0_data.begin(), frame0_data.end(), std::begin(rm_frame0_.data));
    socket_can_.write(&rm_frame0_);
  }
  if (has_frame1) {
    std::copy(frame1_data.begin(), frame1_data.end(), std::begin(rm_frame1_.data));
    socket_can_.write(&rm_frame1_);
  }
}

void CanBus::write(can_frame * frame)
{
  socket_can_.write(frame);
}

void CanBus::frameCallback(const can_frame & frame)
{
  std::lock_guard<std::mutex> guard(mutex_);
  CanFrameStamp frame_stamp;
  frame_stamp.frame = frame;
  frame_stamp.stamp = clock_->now();
  read_buffer_.push_back(frame_stamp);
}
}  // namespace rm_hw
