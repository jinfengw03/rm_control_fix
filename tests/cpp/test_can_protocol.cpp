#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

#include "rm_hw/hardware_interface/can_protocol.hpp"

namespace
{
bool near(double a, double b, double eps = 1e-5)
{
  return std::fabs(a - b) <= eps;
}

void test_rm_motor_decode_wraparound()
{
  const auto coeffs = rm_hw::defaultActuatorCoeffs();
  const auto & rm3508 = coeffs.at("rm_3508");

  rm_hw::RmMotorState st{};
  // Frame 1: q_raw = 8190 (0x1FFE), qd_raw = -120 (0xFF88), cur = 1000 (0x03E8), temp = 42
  uint8_t f1[8] = {0x1F, 0xFE, 0xFF, 0x88, 0x03, 0xE8, 42, 0};
  rm_hw::decodeRmMotorFrame(f1, rm3508, st);
  assert(st.seq == 1 && st.q_circle == 0 && st.temp == 42);
  assert(near(st.pos, 8190.0 * rm3508.act2pos));
  assert(near(st.vel, -120.0 * rm3508.act2vel));
  assert(near(st.effort, 1000.0 * rm3508.act2eff));

  // Frame 2: forward wrap 8190 -> 5 (delta = +7 counts, continuous with 8192 counts/rev)
  const double prev_pos = st.pos;
  uint8_t f2[8] = {0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 42, 0};
  rm_hw::decodeRmMotorFrame(f2, rm3508, st);
  assert(st.q_circle == 1);
  assert(near(st.pos - prev_pos, 7.0 * rm3508.act2pos));

  // Frame 3: reverse wrap 5 -> 8190 (delta = -7 counts)
  rm_hw::decodeRmMotorFrame(f1, rm3508, st);
  assert(st.q_circle == 0);
  assert(near(st.pos, prev_pos));
}

void test_rm_motor_encode_golden()
{
  const auto coeffs = rm_hw::defaultActuatorCoeffs();
  const auto & rm2006 = coeffs.at("rm_2006");

  // id 0x201: +0.18 Nm -> raw +1000 (0x03E8)
  // id 0x202: halted -> skipped (remains 0x0000)
  // id 0x204: -10.0 Nm -> clamped to -10000 (0xD8F0)
  // id 0x206: +0.36 Nm -> raw +2000 (0x07D0) in frame1 slot 1
  std::vector<rm_hw::RmMotorCommand> cmds = {
    {0x201, false, 0.18, rm2006},
    {0x202, true, 0.50, rm2006},
    {0x204, false, -10.0, rm2006},
    {0x206, false, 0.36, rm2006},
  };

  std::array<uint8_t, 8> f0{}, f1{};
  bool has_f0 = false, has_f1 = false;
  rm_hw::encodeRmMotorFrames(cmds, f0, has_f0, f1, has_f1);

  assert(has_f0 && has_f1);
  assert((f0 == std::array<uint8_t, 8>{0x03, 0xE8, 0x00, 0x00, 0x00, 0x00, 0xD8, 0xF0}));
  assert((f1 == std::array<uint8_t, 8>{0x00, 0x00, 0x07, 0xD0, 0x00, 0x00, 0x00, 0x00}));
}

void test_cheetah_roundtrip_and_clamp()
{
  const auto coeffs = rm_hw::defaultActuatorCoeffs();
  const auto & cheetah = coeffs.at("cheetah");

  rm_hw::CheetahMotorCommand cmd{1.5, -2.0, 20.0, 1.0, 3.5};
  std::array<uint8_t, 8> tx{};
  rm_hw::encodeCheetahFrame(cmd, cheetah, tx);

  // Build RX frame matching MIT Cheetah feedback layout: [id, q_hi, q_lo, qd_hi, qd_lo|tau_hi, tau_lo]
  uint8_t rx[8] = {
    0x01, tx[0], tx[1], tx[2],
    static_cast<uint8_t>((tx[3] & 0xF0u) | (tx[6] & 0x0Fu)), tx[7], 0, 0};
  rm_hw::CheetahMotorState st{};
  rm_hw::decodeCheetahFrame(rx, cheetah, st);
  assert(near(st.pos, 1.5, 1e-2));
  assert(near(st.vel, -2.0, 0.1));
  assert(near(st.effort, 3.5, 0.05));
}

void test_imu_and_tof_decode()
{
  const double gyro_offset[3] = {0.01, -0.02, 0.0};
  // Little-endian int16: gx=100 (0x0064), gy=-200 (0xFF38), gz=50 (0x0032)
  // 11-bit signed temp = -16 (0x7F0 -> byte6 = 0xFE, byte7 = 0x00)
  uint8_t gyro_frame[8] = {0x64, 0x00, 0x38, 0xFF, 0x32, 0x00, 0xFE, 0x00};
  double gyro[3]{};
  double temp = 0.0;
  rm_hw::decodeImuGyroFrame(gyro_frame, 0.001, gyro_offset, 0.125, 23.0, gyro, temp);
  assert(near(gyro[0], 0.11));
  assert(near(gyro[1], -0.22));
  assert(near(gyro[2], 0.05));
  assert(near(temp, 21.0));

  uint8_t accel_frame[8] = {0x00, 0x04, 0x00, 0xFC, 0x00, 0x10, 0x03, 0x00};
  double acc[3]{};
  bool cam_trig = false, enabled_trig = false;
  rm_hw::decodeImuAccelFrame(accel_frame, 0.002, acc, cam_trig, enabled_trig);
  assert(near(acc[0], 2.048));
  assert(near(acc[1], -2.048));
  assert(near(acc[2], 8.192));
  assert(cam_trig && enabled_trig);

  uint8_t tof_frame[8] = {0x2C, 0x01, 0xE8, 0x03, 0, 0, 0, 0};  // 300, 1000
  double dist = 0.0, strength = 0.0;
  rm_hw::decodeTofFrame(tof_frame, dist, strength);
  assert(near(dist, 300.0));
  assert(near(strength, 1000.0));
}
}  // namespace

int main()
{
  test_rm_motor_decode_wraparound();
  test_rm_motor_encode_golden();
  test_cheetah_roundtrip_and_clamp();
  test_imu_and_tof_decode();
  std::cout << "test_can_protocol PASSED\n";
  return 0;
}
