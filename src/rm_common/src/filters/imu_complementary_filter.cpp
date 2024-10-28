/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_common/filters/imu_complementary_filter.hpp"

namespace rm_common
{
void ImuComplementaryFilter::filterUpdate(
  double ax, double ay, double az,
  double wx, double wy, double wz,
  double dt)
{
  filter_.update(ax, ay, az, wx, wy, wz, dt);
}

void ImuComplementaryFilter::getOrientation(double & q0, double & q1, double & q2, double & q3) const
{
  filter_.getOrientation(q0, q1, q2, q3);
}

bool ImuComplementaryFilter::initFilter(const ImuFilterConfig & config)
{
  config_ = config;
  resetFilter();
  return true;
}

void ImuComplementaryFilter::resetFilter()
{
  filter_.reset();
  filter_.setDoBiasEstimation(config_.do_bias_estimation);
  filter_.setDoAdaptiveGain(config_.do_adaptive_gain);
  filter_.setGainAcc(config_.gain_acc);
  filter_.setGainMag(config_.gain_mag);
  filter_.setBiasAlpha(config_.bias_alpha);
}
}  // namespace rm_common
