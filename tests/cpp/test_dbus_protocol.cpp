#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "rm_dbus/dbus_protocol.hpp"

namespace
{
bool near(double a, double b, double eps = 1e-6)
{
  return std::fabs(a - b) <= eps;
}

void packDbusFrame(
  uint16_t ch0, uint16_t ch1, uint16_t ch2, uint16_t ch3,
  uint8_t s0, uint8_t s1,
  int16_t mx, int16_t my, int16_t mz,
  uint8_t ml, uint8_t mr,
  uint16_t key, uint16_t wheel,
  uint8_t out[18])
{
  out[0] = static_cast<uint8_t>(ch0 & 0xFFu);
  out[1] = static_cast<uint8_t>(((ch0 >> 8u) & 0x07u) | ((ch1 & 0x1Fu) << 3u));
  out[2] = static_cast<uint8_t>(((ch1 >> 5u) & 0x3Fu) | ((ch2 & 0x03u) << 6u));
  out[3] = static_cast<uint8_t>((ch2 >> 2u) & 0xFFu);
  out[4] = static_cast<uint8_t>(((ch2 >> 10u) & 0x01u) | ((ch3 & 0x7Fu) << 1u));
  out[5] = static_cast<uint8_t>(((ch3 >> 7u) & 0x0Fu) | ((s0 & 0x03u) << 4u) | ((s1 & 0x03u) << 6u));
  out[6] = static_cast<uint8_t>(static_cast<uint16_t>(mx) & 0xFFu);
  out[7] = static_cast<uint8_t>((static_cast<uint16_t>(mx) >> 8u) & 0xFFu);
  out[8] = static_cast<uint8_t>(static_cast<uint16_t>(my) & 0xFFu);
  out[9] = static_cast<uint8_t>((static_cast<uint16_t>(my) >> 8u) & 0xFFu);
  out[10] = static_cast<uint8_t>(static_cast<uint16_t>(mz) & 0xFFu);
  out[11] = static_cast<uint8_t>((static_cast<uint16_t>(mz) >> 8u) & 0xFFu);
  out[12] = ml;
  out[13] = mr;
  out[14] = static_cast<uint8_t>(key & 0xFFu);
  out[15] = static_cast<uint8_t>((key >> 8u) & 0xFFu);
  out[16] = static_cast<uint8_t>(wheel & 0xFFu);
  out[17] = static_cast<uint8_t>((wheel >> 8u) & 0xFFu);
}

void test_neutral_and_deadband()
{
  uint8_t frame[18]{};
  packDbusFrame(1024, 1024 + 9, 1024 - 10, 1024 + 10, 3, 1, 0, 0, 0, 0, 0, 0, 1024, frame);

  rm_dbus::DBusRawData raw{};
  assert(rm_dbus::unpackDbusFrame(frame, raw));
  assert(raw.ch0 == 0 && raw.ch1 == 0 && raw.ch2 == 0 && raw.ch3 == 0);
  assert(raw.s0 == 3 && raw.s1 == 1);

  rm_dbus::DBusDecodedData dec{};
  rm_dbus::normalizeDbusData(raw, dec);
  assert(near(dec.ch_r_x, 0.0) && near(dec.ch_r_y, 0.0));
  assert(near(dec.ch_l_x, 0.0) && near(dec.ch_l_y, 0.0));
  assert(dec.s_r == 3 && dec.s_l == 1);
  assert(near(dec.wheel, 0.0));
}

void test_full_range_mouse_and_keys()
{
  uint8_t frame[18]{};
  // All 16 keyboard bits set = 0xFFFF, ch0=+660, ch1=-660, ch2=+330, ch3=-330
  packDbusFrame(
    1684, 364, 1354, 694,
    2, 3,
    1600, -800, 400,
    1, 0,
    0xA55Au, 1684,
    frame);

  rm_dbus::DBusRawData raw{};
  assert(rm_dbus::unpackDbusFrame(frame, raw));
  assert(raw.ch0 == 660 && raw.ch1 == -660 && raw.ch2 == 330 && raw.ch3 == -330);

  rm_dbus::DBusDecodedData dec{};
  rm_dbus::normalizeDbusData(raw, dec);
  assert(near(dec.ch_r_x, 1.0));
  assert(near(dec.ch_r_y, -1.0));
  assert(near(dec.ch_l_x, 0.5));
  assert(near(dec.ch_l_y, -0.5));
  assert(dec.s_r == 2 && dec.s_l == 3);
  assert(near(dec.m_x, 1.0) && near(dec.m_y, -0.5) && near(dec.m_z, 0.25));
  assert(dec.p_l && !dec.p_r);
  assert(near(dec.wheel, 1.0));

  // 0xA55A = 1010_0101_0101_1010
  assert(!dec.key_w && dec.key_s && !dec.key_a && dec.key_d);
  assert(dec.key_shift && !dec.key_ctrl && dec.key_q && !dec.key_e);
  assert(dec.key_r && !dec.key_f && dec.key_g && !dec.key_z);
  assert(!dec.key_x && dec.key_c && !dec.key_v && dec.key_b);
}

void test_reject_out_of_range()
{
  uint8_t frame[18]{};
  packDbusFrame(1685, 1024, 1024, 1024, 1, 1, 0, 0, 0, 0, 0, 0, 1024, frame);
  rm_dbus::DBusRawData raw{};
  assert(!rm_dbus::unpackDbusFrame(frame, raw));
}
}  // namespace

int main()
{
  test_neutral_and_deadband();
  test_full_range_mouse_and_keys();
  test_reject_out_of_range();
  std::cout << "test_dbus_protocol PASSED\n";
  return 0;
}
