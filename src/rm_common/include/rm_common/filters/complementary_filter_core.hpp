/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cmath>

namespace rm_common
{
/**
 * @brief Lightweight complementary IMU orientation filter (pure C++, no ROS dependency).
 *
 * Estimates the orientation quaternion q = (w, x, y, z) rotating body frame vectors
 * into the ENU world frame, following Roberto Valenti's complementary filter formulation.
 */
class ComplementaryFilterCore
{
public:
  static constexpr double kGravity = 9.81;

  void setGainAcc(double gain_acc) { gain_acc_ = gain_acc; }
  void setGainMag(double gain_mag) { gain_mag_ = gain_mag; }
  void setDoBiasEstimation(bool enabled) { do_bias_estimation_ = enabled; }
  void setBiasAlpha(double bias_alpha) { bias_alpha_ = bias_alpha; }
  void setDoAdaptiveGain(bool enabled) { do_adaptive_gain_ = enabled; }

  double gainAcc() const { return gain_acc_; }
  double gainMag() const { return gain_mag_; }

  void reset()
  {
    q0_ = 1.0;
    q1_ = 0.0;
    q2_ = 0.0;
    q3_ = 0.0;
    wx_bias_ = 0.0;
    wy_bias_ = 0.0;
    wz_bias_ = 0.0;
    initialized_ = false;
  }

  void getOrientation(double & q0, double & q1, double & q2, double & q3) const
  {
    q0 = q0_;
    q1 = q1_;
    q2 = q2_;
    q3 = q3_;
  }

  void update(double ax, double ay, double az, double wx, double wy, double wz, double dt)
  {
    if (dt <= 0.0) {
      return;
    }

    if (!initialized_) {
      initializeFromAccel(ax, ay, az);
      initialized_ = true;
      return;
    }

    const double acc_norm = std::sqrt(ax * ax + ay * ay + az * az);

    if (do_bias_estimation_ && acc_norm > 0.0) {
      const double acc_err = std::fabs(acc_norm - kGravity);
      const double w_norm = std::sqrt(wx * wx + wy * wy + wz * wz);
      if (acc_err < 0.2 && w_norm < 0.2) {
        wx_bias_ += bias_alpha_ * (wx - wx_bias_);
        wy_bias_ += bias_alpha_ * (wy - wy_bias_);
        wz_bias_ += bias_alpha_ * (wz - wz_bias_);
      }
    }

    // Gyro integration: q_pred = q + 0.5 * dt * (q * [0, w_unbiased])
    const double wx_u = wx - wx_bias_;
    const double wy_u = wy - wy_bias_;
    const double wz_u = wz - wz_bias_;

    double qp0 = q0_ + 0.5 * dt * (-q1_ * wx_u - q2_ * wy_u - q3_ * wz_u);
    double qp1 = q1_ + 0.5 * dt * (q0_ * wx_u + q2_ * wz_u - q3_ * wy_u);
    double qp2 = q2_ + 0.5 * dt * (q0_ * wy_u - q1_ * wz_u + q3_ * wx_u);
    double qp3 = q3_ + 0.5 * dt * (q0_ * wz_u + q1_ * wy_u - q2_ * wx_u);
    normalizeQuaternion(qp0, qp1, qp2, qp3);

    if (acc_norm < 1e-6 || gain_acc_ <= 0.0) {
      q0_ = qp0;
      q1_ = qp1;
      q2_ = qp2;
      q3_ = qp3;
      return;
    }

    // Rotate normalized acceleration from body frame into world frame: v = R(qp) * a_hat
    const double anx = ax / acc_norm;
    const double any = ay / acc_norm;
    const double anz = az / acc_norm;

    double vx = 0.0;
    double vy = 0.0;
    double vz = 0.0;
    rotateVectorByQuaternion(qp0, qp1, qp2, qp3, anx, any, anz, vx, vy, vz);

    // Shortest-arc correction quaternion in world frame aligning v -> (0, 0, 1)
    double dq0 = 1.0;
    double dq1 = 0.0;
    double dq2 = 0.0;
    double dq3 = 0.0;
    if (vz >= 0.0) {
      dq0 = std::sqrt((vz + 1.0) * 0.5);
      dq1 = vy / (2.0 * dq0);
      dq2 = -vx / (2.0 * dq0);
      dq3 = 0.0;
    } else {
      const double inv = std::sqrt((1.0 - vz) * 0.5);
      dq0 = vy / (2.0 * inv);
      dq1 = inv;
      dq2 = 0.0;
      dq3 = -vx / (2.0 * inv);
    }

    double gain = gain_acc_;
    if (do_adaptive_gain_) {
      const double rel_err = std::fabs(acc_norm - kGravity) / kGravity;
      double factor = 1.0;
      if (rel_err > 0.2) {
        factor = 0.0;
      } else if (rel_err > 0.1) {
        factor = (0.2 - rel_err) / 0.1;
      }
      gain *= factor;
    }

    if (gain <= 0.0) {
      q0_ = qp0;
      q1_ = qp1;
      q2_ = qp2;
      q3_ = qp3;
      return;
    }

    // Scale correction quaternion toward identity (1, 0, 0, 0)
    scaleQuaternion(gain, dq0, dq1, dq2, dq3);

    // Apply world-frame correction: q = dq * qp
    quaternionMultiply(dq0, dq1, dq2, dq3, qp0, qp1, qp2, qp3, q0_, q1_, q2_, q3_);
    normalizeQuaternion(q0_, q1_, q2_, q3_);
  }

private:
  static void normalizeQuaternion(double & w, double & x, double & y, double & z)
  {
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n > 1e-12) {
      const double inv = 1.0 / n;
      w *= inv;
      x *= inv;
      y *= inv;
      z *= inv;
    } else {
      w = 1.0;
      x = 0.0;
      y = 0.0;
      z = 0.0;
    }
  }

  static void quaternionMultiply(
    double pw, double px, double py, double pz,
    double qw, double qx, double qy, double qz,
    double & rw, double & rx, double & ry, double & rz)
  {
    rw = pw * qw - px * qx - py * qy - pz * qz;
    rx = pw * qx + px * qw + py * qz - pz * qy;
    ry = pw * qy - px * qz + py * qw + pz * qx;
    rz = pw * qz + px * qy - py * qx + pz * qw;
  }

  static void rotateVectorByQuaternion(
    double qw, double qx, double qy, double qz,
    double vx, double vy, double vz,
    double & rx, double & ry, double & rz)
  {
    // r = q * [0, v] * q*
    double tw, tx, ty, tz;
    quaternionMultiply(qw, qx, qy, qz, 0.0, vx, vy, vz, tw, tx, ty, tz);
    double rw;
    quaternionMultiply(tw, tx, ty, tz, qw, -qx, -qy, -qz, rw, rx, ry, rz);
  }

  static void scaleQuaternion(double gain, double & w, double & x, double & y, double & z)
  {
    if (w < 0.0) {
      w = -w;
      x = -x;
      y = -y;
      z = -z;
    }
    if (w > 0.9) {
      w = (1.0 - gain) + gain * w;
      x *= gain;
      y *= gain;
      z *= gain;
    } else {
      const double angle = std::acos(std::fmin(1.0, std::fmax(-1.0, w)));
      const double sin_angle = std::sin(angle);
      if (std::fabs(sin_angle) > 1e-9) {
        const double A = std::sin(angle * (1.0 - gain)) / sin_angle;
        const double B = std::sin(angle * gain) / sin_angle;
        w = A + B * w;
        x = B * x;
        y = B * y;
        z = B * z;
      }
    }
    normalizeQuaternion(w, x, y, z);
  }

  void initializeFromAccel(double ax, double ay, double az)
  {
    const double n = std::sqrt(ax * ax + ay * ay + az * az);
    if (n < 1e-6) {
      q0_ = 1.0;
      q1_ = 0.0;
      q2_ = 0.0;
      q3_ = 0.0;
      return;
    }
    const double vx = ax / n;
    const double vy = ay / n;
    const double vz = az / n;
    if (vz >= 0.0) {
      q0_ = std::sqrt((vz + 1.0) * 0.5);
      q1_ = vy / (2.0 * q0_);
      q2_ = -vx / (2.0 * q0_);
      q3_ = 0.0;
    } else {
      const double inv = std::sqrt((1.0 - vz) * 0.5);
      q0_ = vy / (2.0 * inv);
      q1_ = inv;
      q2_ = 0.0;
      q3_ = -vx / (2.0 * inv);
    }
    normalizeQuaternion(q0_, q1_, q2_, q3_);
  }

  double q0_{1.0};
  double q1_{0.0};
  double q2_{0.0};
  double q3_{0.0};
  double wx_bias_{0.0};
  double wy_bias_{0.0};
  double wz_bias_{0.0};
  double gain_acc_{0.01};
  double gain_mag_{0.01};
  double bias_alpha_{0.01};
  bool do_bias_estimation_{false};
  bool do_adaptive_gain_{true};
  bool initialized_{false};
};

}  // namespace rm_common
