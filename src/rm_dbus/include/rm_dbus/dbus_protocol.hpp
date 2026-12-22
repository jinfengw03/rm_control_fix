/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace rm_dbus
{
constexpr int kDbusFrameSize = 18;
constexpr int16_t kChannelCenter = 1024;
constexpr int16_t kChannelDeadband = 10;
constexpr int16_t kChannelMax = 660;

struct DBusRawData
{
  int16_t ch0{0};
  int16_t ch1{0};
  int16_t ch2{0};
  int16_t ch3{0};
  uint8_t s0{0};
  uint8_t s1{0};
  int16_t wheel{0};

  int16_t x{0};
  int16_t y{0};
  int16_t z{0};

  uint8_t l{0};
  uint8_t r{0};
  uint16_t key{0};
};

struct DBusDecodedData
{
  double ch_l_x{0.0};
  double ch_l_y{0.0};
  double ch_r_x{0.0};
  double ch_r_y{0.0};
  uint8_t s_l{0};
  uint8_t s_r{0};
  double wheel{0.0};
  double m_x{0.0};
  double m_y{0.0};
  double m_z{0.0};
  bool p_l{false};
  bool p_r{false};
  bool key_w{false};
  bool key_s{false};
  bool key_a{false};
  bool key_d{false};
  bool key_shift{false};
  bool key_ctrl{false};
  bool key_q{false};
  bool key_e{false};
  bool key_r{false};
  bool key_f{false};
  bool key_g{false};
  bool key_z{false};
  bool key_x{false};
  bool key_c{false};
  bool key_v{false};
  bool key_b{false};
};

/**
 * @brief Unpack an 18-byte DJI DR16/DBUS frame.
 * @return true if channel values are within [-660, 660], false otherwise.
 */
inline bool unpackDbusFrame(const uint8_t buff[kDbusFrameSize], DBusRawData & out)
{
  int16_t ch0 = static_cast<int16_t>(
    ((static_cast<uint16_t>(buff[0]) | (static_cast<uint16_t>(buff[1]) << 8)) & 0x07FFu) -
    kChannelCenter);
  int16_t ch1 = static_cast<int16_t>(
    (((static_cast<uint16_t>(buff[1]) >> 3) | (static_cast<uint16_t>(buff[2]) << 5)) & 0x07FFu) -
    kChannelCenter);
  int16_t ch2 = static_cast<int16_t>(
    (((static_cast<uint16_t>(buff[2]) >> 6) | (static_cast<uint16_t>(buff[3]) << 2) |
      (static_cast<uint16_t>(buff[4]) << 10)) & 0x07FFu) -
    kChannelCenter);
  int16_t ch3 = static_cast<int16_t>(
    (((static_cast<uint16_t>(buff[4]) >> 1) | (static_cast<uint16_t>(buff[5]) << 7)) & 0x07FFu) -
    kChannelCenter);

  if (ch0 >= -kChannelDeadband && ch0 <= kChannelDeadband) {
    ch0 = 0;
  }
  if (ch1 >= -kChannelDeadband && ch1 <= kChannelDeadband) {
    ch1 = 0;
  }
  if (ch2 >= -kChannelDeadband && ch2 <= kChannelDeadband) {
    ch2 = 0;
  }
  if (ch3 >= -kChannelDeadband && ch3 <= kChannelDeadband) {
    ch3 = 0;
  }

  if (std::abs(ch0) > kChannelMax || std::abs(ch1) > kChannelMax ||
    std::abs(ch2) > kChannelMax || std::abs(ch3) > kChannelMax)
  {
    return false;
  }

  out.ch0 = ch0;
  out.ch1 = ch1;
  out.ch2 = ch2;
  out.ch3 = ch3;
  out.s0 = static_cast<uint8_t>((buff[5] >> 4) & 0x03u);
  out.s1 = static_cast<uint8_t>(((buff[5] >> 4) & 0x0Cu) >> 2);
  out.x = static_cast<int16_t>(
    static_cast<uint16_t>(buff[6]) | (static_cast<uint16_t>(buff[7]) << 8));
  out.y = static_cast<int16_t>(
    static_cast<uint16_t>(buff[8]) | (static_cast<uint16_t>(buff[9]) << 8));
  out.z = static_cast<int16_t>(
    static_cast<uint16_t>(buff[10]) | (static_cast<uint16_t>(buff[11]) << 8));
  out.l = buff[12];
  out.r = buff[13];
  out.key = static_cast<uint16_t>(
    static_cast<uint16_t>(buff[14]) | (static_cast<uint16_t>(buff[15]) << 8));
  out.wheel = static_cast<int16_t>(
    static_cast<uint16_t>(buff[16]) | (static_cast<uint16_t>(buff[17]) << 8)) - kChannelCenter;
  return true;
}

inline void normalizeDbusData(const DBusRawData & raw, DBusDecodedData & out)
{
  out.ch_r_x = static_cast<double>(raw.ch0) / 660.0;
  out.ch_r_y = static_cast<double>(raw.ch1) / 660.0;
  out.ch_l_x = static_cast<double>(raw.ch2) / 660.0;
  out.ch_l_y = static_cast<double>(raw.ch3) / 660.0;
  out.m_x = static_cast<double>(raw.x) / 1600.0;
  out.m_y = static_cast<double>(raw.y) / 1600.0;
  out.m_z = static_cast<double>(raw.z) / 1600.0;
  out.wheel = static_cast<double>(raw.wheel) / 660.0;

  if (raw.s1 != 0) {
    out.s_l = raw.s1;
  }
  if (raw.s0 != 0) {
    out.s_r = raw.s0;
  }
  out.p_l = (raw.l != 0);
  out.p_r = (raw.r != 0);

  out.key_w = (raw.key & 0x0001u) != 0;
  out.key_s = (raw.key & 0x0002u) != 0;
  out.key_a = (raw.key & 0x0004u) != 0;
  out.key_d = (raw.key & 0x0008u) != 0;
  out.key_shift = (raw.key & 0x0010u) != 0;
  out.key_ctrl = (raw.key & 0x0020u) != 0;
  out.key_q = (raw.key & 0x0040u) != 0;
  out.key_e = (raw.key & 0x0080u) != 0;
  out.key_r = (raw.key & 0x0100u) != 0;
  out.key_f = (raw.key & 0x0200u) != 0;
  out.key_g = (raw.key & 0x0400u) != 0;
  out.key_z = (raw.key & 0x0800u) != 0;
  out.key_x = (raw.key & 0x1000u) != 0;
  out.key_c = (raw.key & 0x2000u) != 0;
  out.key_v = (raw.key & 0x4000u) != 0;
  out.key_b = (raw.key & 0x8000u) != 0;
}

}  // namespace rm_dbus
