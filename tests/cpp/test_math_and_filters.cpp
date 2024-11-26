#include <cassert>
#include <cmath>
#include <iostream>

#include "rm_common/filters/complementary_filter_core.hpp"
#include "rm_common/filters/lowpass_filter_core.hpp"
#include "rm_common/utilities/math_utilities.hpp"

namespace
{
bool near(double a, double b, double eps = 1e-6)
{
  return std::fabs(a - b) <= eps;
}

void test_math_utilities()
{
  assert(near(angularMinus(0.1, 2.0 * M_PI - 0.1), 0.2));
  assert(near(angularMinus(2.0 * M_PI - 0.1, 0.1), -0.2));
  assert(near(angularMinus(0.5, 0.5), 0.0));

  assert(near(minAbs(5.0, 3.0), 3.0));
  assert(near(minAbs(-5.0, 3.0), -3.0));
  assert(near(minAbs(-2.0, 3.0), -2.0));
  assert(near(minAbs(-5.0, -3.0), -3.0));

  assert(sgn(2.5) == 1);
  assert(sgn(-2.5) == -1);
  assert(sgn(0.0) == 0);
  assert(near(square(-4.0), 16.0));
  assert(alpha(10.0, 100.0) > 0.0 && alpha(10.0, 100.0) < 1.0);
}

void test_lowpass_filter_dc_gain_and_attenuation()
{
  rm_common::LowpassFilterCore lpf(10.0);
  // First sample initializes timestamp and returns false.
  assert(!lpf.input(1.0, 0.0));

  // Non-positive dt must be rejected without corrupting state.
  assert(!lpf.input(1.0, 0.0));
  assert(!lpf.input(1.0, -0.001));

  // Step response to DC=5.0 at 1 kHz must converge to 5.0 (unity DC gain).
  for (int i = 1; i <= 500; ++i) {
    assert(lpf.input(5.0, 0.001 * i));
  }
  assert(near(lpf.output(), 5.0, 1e-3));

  // Reset clears state and requires a new initial timestamp.
  lpf.reset();
  assert(near(lpf.output(), 0.0));
  assert(!lpf.input(1.0, 10.0));

  // High-frequency sine (200 Hz) with 10 Hz cutoff should be heavily attenuated.
  double max_abs_out = 0.0;
  for (int i = 1; i <= 500; ++i) {
    const double t = 10.0 + 0.001 * i;
    const double x = std::sin(2.0 * M_PI * 200.0 * t);
    lpf.input(x, t);
    if (i > 100) {
      max_abs_out = std::fmax(max_abs_out, std::fabs(lpf.output()));
    }
  }
  assert(max_abs_out < 0.05);
}

void test_complementary_filter()
{
  rm_common::ComplementaryFilterCore f;
  f.setGainAcc(0.05);
  f.setDoAdaptiveGain(false);
  f.setDoBiasEstimation(false);

  // Flat sensor: accel = (0, 0, +9.81) -> identity quaternion
  f.update(0.0, 0.0, 9.81, 0.0, 0.0, 0.0, 0.01);
  f.update(0.0, 0.0, 9.81, 0.0, 0.0, 0.0, 0.01);
  double qw, qx, qy, qz;
  f.getOrientation(qw, qx, qy, qz);
  assert(near(qw, 1.0, 1e-6));
  assert(near(qx, 0.0, 1e-6));
  assert(near(qy, 0.0, 1e-6));
  assert(near(qz, 0.0, 1e-6));

  // Integrate pure yaw rate wz = pi/2 rad/s for 1 second -> +90 deg around Z
  for (int i = 0; i < 100; ++i) {
    f.update(0.0, 0.0, 9.81, 0.0, 0.0, M_PI * 0.5, 0.01);
  }
  f.getOrientation(qw, qx, qy, qz);
  const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  assert(near(norm, 1.0, 1e-6));
  assert(near(qw, std::cos(M_PI / 4.0), 1e-2));
  assert(near(qz, std::sin(M_PI / 4.0), 1e-2));

  // Tilted sensor: rotated +30 deg about Y => gravity reaction in body is (-sin30, 0, cos30) * g
  f.reset();
  const double pitch = M_PI / 6.0;
  const double ax = -9.81 * std::sin(pitch);
  const double az = 9.81 * std::cos(pitch);
  for (int i = 0; i < 50; ++i) {
    f.update(ax, 0.0, az, 0.0, 0.0, 0.0, 0.01);
  }
  f.getOrientation(qw, qx, qy, qz);
  assert(near(qw, std::cos(pitch * 0.5), 1e-3));
  assert(near(qy, std::sin(pitch * 0.5), 1e-3));
  assert(near(qx, 0.0, 1e-3));
  assert(near(qz, 0.0, 1e-3));
}
}  // namespace

int main()
{
  test_math_utilities();
  test_lowpass_filter_dc_gain_and_attenuation();
  test_complementary_filter();
  std::cout << "test_math_and_filters PASSED\n";
  return 0;
}
