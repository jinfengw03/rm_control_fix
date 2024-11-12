/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>

#include "rm_common/utilities/math_utilities.hpp"

namespace rm_hw
{
struct ActCoeff
{
  double act2pos{0.0};
  double act2vel{0.0};
  double act2eff{0.0};
  double pos2act{0.0};
  double vel2act{0.0};
  double eff2act{0.0};
  double max_out{0.0};
  double act2pos_offset{0.0};
  double act2vel_offset{0.0};
  double act2eff_offset{0.0};
  double kp2act{0.0};
  double kd2act{0.0};
};

struct RmMotorState
{
  uint64_t seq{0};
  uint16_t q_raw{0};
  int16_t qd_raw{0};
  uint8_t temp{0};
  int64_t q_circle{0};
  uint16_t q_last{0};
  double offset{0.0};
  double pos{0.0};
  double vel{0.0};
  double effort{0.0};
};

struct RmMotorCommand
{
  uint32_t can_id{0};
  bool halted{false};
  double exe_effort{0.0};
  ActCoeff coeff{};
};

struct CheetahMotorState
{
  uint64_t seq{0};
  uint16_t q_raw{0};
  int64_t q_circle{0};
  double offset{0.0};
  double pos{0.0};
  double vel{0.0};
  double effort{0.0};
};

struct CheetahMotorCommand
{
  double cmd_pos{0.0};
  double cmd_vel{0.0};
  double kp{0.0};
  double kd{0.0};
  double exe_effort{0.0};
};

inline std::unordered_map<std::string, ActCoeff> defaultActuatorCoeffs()
{
  std::unordered_map<std::string, ActCoeff> coeffs;

  ActCoeff rm3508{};
  rm3508.act2pos = 0.0007669903;  // 2*pi / 8192
  rm3508.act2vel = 0.1047197551;  // 2*pi / 60
  rm3508.act2eff = 1.90702994e-5;
  rm3508.eff2act = 52437.561519;
  rm3508.max_out = 16384.0;
  coeffs["rm_3508"] = rm3508;

  ActCoeff rm6020{};
  rm6020.act2pos = 0.0007670840;  // 2*pi / 8192
  rm6020.act2vel = 0.1047197551;  // 2*pi / 60
  rm6020.act2eff = 5.880969e-5;
  rm6020.eff2act = 25000.0;
  rm6020.max_out = 30000.0;
  coeffs["rm_6020"] = rm6020;

  ActCoeff rm2006{};
  rm2006.act2pos = 2.13078897e-5;  // (2*pi / 8192) / 36
  rm2006.act2vel = 0.0029088820;   // (2*pi / 60) / 36
  rm2006.act2eff = 0.00018;
  rm2006.eff2act = 5555.5555555;
  rm2006.max_out = 10000.0;
  coeffs["rm_2006"] = rm2006;

  ActCoeff cheetah{};
  cheetah.act2pos = 3.81475547e-4;  // 25 / 65535
  cheetah.act2vel = 0.0317446031;   // 130 / 4095
  cheetah.act2eff = 0.008791208;    // 36 / 4095
  cheetah.pos2act = 2621.4;         // 65535 / 25
  cheetah.vel2act = 31.5;           // 4095 / 130
  cheetah.eff2act = 113.75;         // 4095 / 36
  cheetah.max_out = 0.0;
  cheetah.act2pos_offset = -12.5;
  cheetah.act2vel_offset = -65.0;
  cheetah.act2eff_offset = -18.0;
  cheetah.kp2act = 8.19;            // 4095 / 500
  cheetah.kd2act = 819.0;           // 4095 / 5
  coeffs["cheetah"] = cheetah;

  return coeffs;
}

inline int16_t readBeInt16(const uint8_t * data, int idx)
{
  return static_cast<int16_t>(
    (static_cast<uint16_t>(data[idx]) << 8u) | static_cast<uint16_t>(data[idx + 1]));
}

inline uint16_t readBeUint16(const uint8_t * data, int idx)
{
  return static_cast<uint16_t>(
    (static_cast<uint16_t>(data[idx]) << 8u) | static_cast<uint16_t>(data[idx + 1]));
}

inline int16_t readLeInt16(const uint8_t * data, int idx)
{
  return static_cast<int16_t>(
    (static_cast<uint16_t>(data[idx + 1]) << 8u) | static_cast<uint16_t>(data[idx]));
}

inline void decodeRmMotorFrame(
  const uint8_t data[8],
  const ActCoeff & coeff,
  RmMotorState & state)
{
  state.q_raw = readBeUint16(data, 0);
  state.qd_raw = readBeInt16(data, 2);
  const int16_t cur = readBeInt16(data, 4);
  state.temp = data[6];

  if (state.seq != 0) {
    const int diff = static_cast<int>(state.q_raw) - static_cast<int>(state.q_last);
    if (diff > 4096) {
      state.q_circle--;
    } else if (diff < -4096) {
      state.q_circle++;
    }
  }
  state.seq++;
  state.q_last = state.q_raw;

  // 8192 counts per mechanical revolution matches act2pos = 2*pi / 8192
  state.pos =
    coeff.act2pos * static_cast<double>(static_cast<int64_t>(state.q_raw) + 8192LL * state.q_circle) +
    state.offset;
  state.vel = coeff.act2vel * static_cast<double>(state.qd_raw);
  state.effort = coeff.act2eff * static_cast<double>(cur);
}

inline void encodeRmMotorFrames(
  const std::vector<RmMotorCommand> & commands,
  std::array<uint8_t, 8> & frame0_data,
  bool & has_frame0,
  std::array<uint8_t, 8> & frame1_data,
  bool & has_frame1)
{
  frame0_data.fill(0);
  frame1_data.fill(0);
  has_frame0 = false;
  has_frame1 = false;

  for (const auto & item : commands) {
    if (item.halted) {
      continue;
    }
    const int id = static_cast<int>(item.can_id) - 0x201;
    const double clamped = minAbs(item.coeff.eff2act * item.exe_effort, item.coeff.max_out);
    const int16_t raw = static_cast<int16_t>(std::lround(clamped));
    if (id >= 0 && id < 4) {
      frame0_data[2 * id] = static_cast<uint8_t>((static_cast<uint16_t>(raw) >> 8u) & 0xFFu);
      frame0_data[2 * id + 1] = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFFu);
      has_frame0 = true;
    } else if (id >= 4 && id < 8) {
      const int slot = id - 4;
      frame1_data[2 * slot] = static_cast<uint8_t>((static_cast<uint16_t>(raw) >> 8u) & 0xFFu);
      frame1_data[2 * slot + 1] = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFFu);
      has_frame1 = true;
    }
  }
}

inline void decodeCheetahFrame(
  const uint8_t data[8],
  const ActCoeff & coeff,
  CheetahMotorState & state)
{
  state.q_raw = static_cast<uint16_t>(
    (static_cast<uint16_t>(data[1]) << 8u) | static_cast<uint16_t>(data[2]));
  const uint16_t qd = static_cast<uint16_t>(
    (static_cast<uint16_t>(data[3]) << 4u) | (static_cast<uint16_t>(data[4]) >> 4u));
  const uint16_t cur = static_cast<uint16_t>(
    ((static_cast<uint16_t>(data[4]) & 0x0Fu) << 8u) | static_cast<uint16_t>(data[5]));

  if (state.seq != 0) {
    const double pos_new =
      coeff.act2pos * static_cast<double>(state.q_raw) + coeff.act2pos_offset +
      static_cast<double>(state.q_circle) * 8.0 * M_PI + state.offset;
    if (pos_new - state.pos > 4.0 * M_PI) {
      state.q_circle--;
    } else if (pos_new - state.pos < -4.0 * M_PI) {
      state.q_circle++;
    }
  }
  state.seq++;
  state.pos =
    coeff.act2pos * static_cast<double>(state.q_raw) + coeff.act2pos_offset +
    static_cast<double>(state.q_circle) * 8.0 * M_PI + state.offset;
  state.vel = coeff.act2vel * static_cast<double>(qd) + coeff.act2vel_offset;
  state.effort = coeff.act2eff * static_cast<double>(cur) + coeff.act2eff_offset;
}

inline uint16_t clampUint(double val, uint16_t max_val)
{
  const double rounded = std::lround(val);
  if (rounded <= 0.0) {
    return 0;
  }
  if (rounded >= static_cast<double>(max_val)) {
    return max_val;
  }
  return static_cast<uint16_t>(rounded);
}

inline void encodeCheetahFrame(
  const CheetahMotorCommand & cmd,
  const ActCoeff & coeff,
  std::array<uint8_t, 8> & data)
{
  const uint16_t q_des =
    clampUint(coeff.pos2act * (cmd.cmd_pos - coeff.act2pos_offset), 0xFFFFu);
  const uint16_t qd_des =
    clampUint(coeff.vel2act * (cmd.cmd_vel - coeff.act2vel_offset), 0x0FFFu);
  const uint16_t kp = clampUint(coeff.kp2act * cmd.kp, 0x0FFFu);
  const uint16_t kd = clampUint(coeff.kd2act * cmd.kd, 0x0FFFu);
  const uint16_t tau =
    clampUint(coeff.eff2act * (cmd.exe_effort - coeff.act2eff_offset), 0x0FFFu);

  data[0] = static_cast<uint8_t>((q_des >> 8u) & 0xFFu);
  data[1] = static_cast<uint8_t>(q_des & 0xFFu);
  data[2] = static_cast<uint8_t>((qd_des >> 4u) & 0xFFu);
  data[3] = static_cast<uint8_t>(((qd_des & 0x0Fu) << 4u) | ((kp >> 8u) & 0x0Fu));
  data[4] = static_cast<uint8_t>(kp & 0xFFu);
  data[5] = static_cast<uint8_t>((kd >> 4u) & 0xFFu);
  data[6] = static_cast<uint8_t>(((kd & 0x0Fu) << 4u) | ((tau >> 8u) & 0x0Fu));
  data[7] = static_cast<uint8_t>(tau & 0xFFu);
}

inline void decodeImuGyroFrame(
  const uint8_t data[8],
  double angular_vel_coeff,
  const double angular_vel_offset[3],
  double temp_coeff,
  double temp_offset,
  double angular_vel_out[3],
  double & temperature_out)
{
  angular_vel_out[0] = readLeInt16(data, 0) * angular_vel_coeff + angular_vel_offset[0];
  angular_vel_out[1] = readLeInt16(data, 2) * angular_vel_coeff + angular_vel_offset[1];
  angular_vel_out[2] = readLeInt16(data, 4) * angular_vel_coeff + angular_vel_offset[2];

  int16_t temp = static_cast<int16_t>(
    (static_cast<uint16_t>(data[6]) << 3u) | (static_cast<uint16_t>(data[7]) >> 5u));
  if (temp > 1023) {
    temp -= 2048;
  }
  temperature_out = static_cast<double>(temp) * temp_coeff + temp_offset;
}

inline void decodeImuAccelFrame(
  const uint8_t data[8],
  double accel_coeff,
  double linear_acc_out[3],
  bool & camera_trigger_out,
  bool & enabled_trigger_out)
{
  linear_acc_out[0] = readLeInt16(data, 0) * accel_coeff;
  linear_acc_out[1] = readLeInt16(data, 2) * accel_coeff;
  linear_acc_out[2] = readLeInt16(data, 4) * accel_coeff;
  camera_trigger_out = (data[6] & 0x01u) != 0;
  enabled_trigger_out = (data[6] & 0x02u) != 0;
}

inline void decodeTofFrame(
  const uint8_t data[8],
  double & distance_out,
  double & strength_out)
{
  distance_out = static_cast<double>(readLeInt16(data, 0));
  strength_out = static_cast<double>(readLeInt16(data, 2));
}

}  // namespace rm_hw
