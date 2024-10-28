/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef M_SQRT2
#define M_SQRT2 1.41421356237309504880
#endif

template <typename T>
T angularMinus(T a, T b)
{
  a = std::fmod(a, static_cast<T>(2.0 * M_PI));
  b = std::fmod(b, static_cast<T>(2.0 * M_PI));

  T res1 = a - b;
  T res2 = (a < b) ? (a + static_cast<T>(2.0 * M_PI) - b) : (a - static_cast<T>(2.0 * M_PI) - b);

  return (std::abs(res1) < std::abs(res2)) ? res1 : res2;
}

template <typename T>
T minAbs(T a, T b)
{
  T sign = (a < T(0)) ? T(-1) : T(1);
  return sign * static_cast<T>(std::fmin(std::fabs(a), std::fabs(b)));
}

template <typename T>
int sgn(T val)
{
  return (T(0) < val) - (val < T(0));
}

template <typename T>
T square(T val)
{
  return val * val;
}

template <typename T>
T alpha(T cutoff, double freq)
{
  T tau = static_cast<T>(1.0 / (2.0 * M_PI * cutoff));
  T te = static_cast<T>(1.0 / freq);
  return static_cast<T>(1.0 / (1.0 + tau / te));
}
