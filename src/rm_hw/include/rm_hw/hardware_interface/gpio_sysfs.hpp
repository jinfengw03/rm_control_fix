/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cstdio>
#include <fcntl.h>
#include <string>
#include <unistd.h>

namespace rm_hw
{
enum GpioType
{
  INPUT,
  OUTPUT
};

inline bool setSysfsGpioDirection(
  int pin,
  GpioType type,
  const std::string & sysfs_root = "/sys/class/gpio")
{
  const std::string file = sysfs_root + "/gpio" + std::to_string(pin) + "/direction";
  const int fd = ::open(file.c_str(), O_WRONLY | O_TRUNC);
  if (fd < 0) {
    return false;
  }
  const char * dir = (type == GpioType::INPUT) ? "in" : "out";
  const ssize_t expected = (type == GpioType::INPUT) ? 2 : 3;
  const ssize_t written = ::write(fd, dir, static_cast<size_t>(expected));
  ::close(fd);
  return written == expected;
}

inline bool readSysfsGpioValue(
  int pin,
  bool & value_out,
  const std::string & sysfs_root = "/sys/class/gpio")
{
  const std::string file = sysfs_root + "/gpio" + std::to_string(pin) + "/value";
  FILE * fp = std::fopen(file.c_str(), "r");
  if (fp == nullptr) {
    return false;
  }
  const int state = std::fgetc(fp);
  std::fclose(fp);
  if (state == EOF) {
    return false;
  }
  value_out = (state == '1');
  return true;
}

inline bool writeSysfsGpioValue(
  int pin,
  bool value,
  const std::string & sysfs_root = "/sys/class/gpio")
{
  const std::string file = sysfs_root + "/gpio" + std::to_string(pin) + "/value";
  const int fd = ::open(file.c_str(), O_WRONLY);
  if (fd < 0) {
    return false;
  }
  ::lseek(fd, 0, SEEK_SET);
  const char ch = value ? '1' : '0';
  const ssize_t written = ::write(fd, &ch, 1);
  ::close(fd);
  return written == 1;
}

}  // namespace rm_hw
