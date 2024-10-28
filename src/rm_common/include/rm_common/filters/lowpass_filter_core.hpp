/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cmath>

#include "rm_common/utilities/math_utilities.hpp"

namespace rm_common
{
/**
 * @brief Second-order Butterworth low-pass filter (pure C++, no ROS dependency).
 *
 * Reference: Julius O. Smith III, Intro. to Digital Filters With Audio Applications.
 */
class LowpassFilterCore
{
public:
  explicit LowpassFilterCore(double cutoff_frequency = -1.0)
  : cutoff_frequency_(cutoff_frequency)
  {
  }

  /**
   * @brief Push a new sample and update filter state.
   * @return true if a new filtered output sample was computed, false on first sample
   *         or non-positive delta time.
   */
  bool input(double in, double time_sec)
  {
    in_[2] = in_[1];
    in_[1] = in_[0];
    in_[0] = in;

    if (!has_last_time_) {
      last_time_sec_ = time_sec;
      has_last_time_ = true;
      return false;
    }

    const double dt = time_sec - last_time_sec_;
    last_time_sec_ = time_sec;
    if (dt <= 0.0) {
      return false;
    }
    delta_time_sec_ = dt;

    if (cutoff_frequency_ > 0.0) {
      tan_filt_ = std::tan(cutoff_frequency_ * M_PI * delta_time_sec_);
      if (tan_filt_ <= 0.0 && tan_filt_ > -0.01) {
        tan_filt_ = -0.01;
      }
      if (tan_filt_ >= 0.0 && tan_filt_ < 0.01) {
        tan_filt_ = 0.01;
      }
      c_ = 1.0 / tan_filt_;
    }

    out_[2] = out_[1];
    out_[1] = out_[0];
    const double c2 = c_ * c_;
    const double norm = 1.0 / (1.0 + c2 + M_SQRT2 * c_);
    out_[0] = norm * (
      in_[2] + 2.0 * in_[1] + in_[0] -
      (c2 - M_SQRT2 * c_ + 1.0) * out_[2] -
      (-2.0 * c2 + 2.0) * out_[1]);
    return true;
  }

  double output() const { return out_[0]; }
  double lastInput() const { return in_[0]; }
  double lastDeltaTime() const { return delta_time_sec_; }
  double cutoffFrequency() const { return cutoff_frequency_; }
  void setCutoffFrequency(double cutoff_frequency) { cutoff_frequency_ = cutoff_frequency; }

  void reset()
  {
    for (int i = 0; i < 3; ++i) {
      in_[i] = 0.0;
      out_[i] = 0.0;
    }
    c_ = 1.0;
    tan_filt_ = 1.0;
    delta_time_sec_ = 0.0;
    last_time_sec_ = 0.0;
    has_last_time_ = false;
  }

private:
  double in_[3]{};
  double out_[3]{};
  double cutoff_frequency_{-1.0};
  double c_{1.0};
  double tan_filt_{1.0};
  double last_time_sec_{0.0};
  double delta_time_sec_{0.0};
  bool has_last_time_{false};
};

}  // namespace rm_common
