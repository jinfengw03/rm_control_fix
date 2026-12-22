/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include "rm_common/filters/complementary_filter_core.hpp"
#include "rm_common/filters/imu_filter_base.hpp"

namespace rm_common
{
class ImuComplementaryFilter : public ImuFilterBase
{
public:
  ImuComplementaryFilter() = default;
  void getOrientation(double & q0, double & q1, double & q2, double & q3) const override;

private:
  void filterUpdate(
    double ax, double ay, double az,
    double wx, double wy, double wz,
    double dt) override;
  bool initFilter(const ImuFilterConfig & config) override;
  void resetFilter() override;

  ImuFilterConfig config_{};
  ComplementaryFilterCore filter_{};
};
}  // namespace rm_common
