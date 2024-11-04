/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_dbus/dbus.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#define termios asmtermios  // avoid conflict with termios.h
#include <asm/termios.h>
#undef termios

#include <termios.h>

extern "C" {
extern int ioctl(int fd, unsigned long request, ...) throw();
}

DBus::~DBus()
{
  closePort();
}

void DBus::closePort()
{
  if (port_ >= 0) {
    ::close(port_);
    port_ = -1;
  }
}

bool DBus::init(const char * serial)
{
  closePort();

  if (serial == nullptr || serial[0] == '\0') {
    RCLCPP_ERROR(rclcpp::get_logger("rm_dbus"), "DBus serial device path is empty.");
    return false;
  }

  const int fd = ::open(serial, O_RDWR | O_NOCTTY | O_SYNC);
  if (fd == -1) {
    RCLCPP_ERROR(
      rclcpp::get_logger("rm_dbus"),
      "Failed to open DBus serial port %s: %s",
      serial, std::strerror(errno));
    return false;
  }

  struct termios2 options {};
  if (ioctl(fd, TCGETS2, &options) != 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger("rm_dbus"),
      "TCGETS2 failed on %s: %s",
      serial, std::strerror(errno));
    ::close(fd);
    return false;
  }

  // DJI DR16/DBUS serial format: 100000 baud, 8 data bits, even parity, 1 stop bit (8E1)
  options.c_cflag &= ~CBAUD;
  options.c_cflag |= BOTHER;

  options.c_cflag |= PARENB;
  options.c_cflag &= ~PARODD;
  options.c_cflag &= ~CSTOPB;
  options.c_cflag &= ~CSIZE;
  options.c_cflag |= CS8;

  options.c_ispeed = 100000;
  options.c_ospeed = 100000;
  options.c_iflag &= ~(IXON | IXOFF | IXANY);
  options.c_iflag &= ~IGNBRK;

  options.c_lflag = 0;
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;

  options.c_oflag = 0;
  options.c_cflag |= (CLOCAL | CREAD);

  if (ioctl(fd, TCSETS2, &options) != 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger("rm_dbus"),
      "TCSETS2 failed on %s: %s",
      serial, std::strerror(errno));
    ::close(fd);
    return false;
  }

  port_ = fd;
  RCLCPP_INFO(rclcpp::get_logger("rm_dbus"), "Opened DBus serial port %s (100000 8E1).", serial);
  return true;
}

void DBus::read()
{
  if (port_ < 0) {
    is_updated_ = false;
    success_ = false;
    return;
  }

  uint8_t read_byte = 0;
  int timeout = 0;
  int count = 0;
  while (timeout < 10) {
    const ssize_t n = ::read(port_, &read_byte, sizeof(read_byte));
    if (n == 0) {
      timeout++;
    } else if (n == 1) {
      for (int i = 0; i < rm_dbus::kDbusFrameSize - 1; ++i) {
        buff_[i] = buff_[i + 1];
      }
      buff_[rm_dbus::kDbusFrameSize - 1] = read_byte;
      count++;
      timeout = 0;
    } else {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        timeout++;
      } else {
        static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          rclcpp::get_logger("rm_dbus"),
          steady_clock,
          2000,
          "DBus serial read error: %s", std::strerror(errno));
        break;
      }
    }
  }

  if (count < rm_dbus::kDbusFrameSize) {
    d_bus_data_ = rm_dbus::DBusRawData{};
    is_updated_ = false;
    success_ = false;
    return;
  }

  unpack();
  is_updated_ = success_;
}

void DBus::unpack()
{
  success_ = rm_dbus::unpackDbusFrame(buff_, d_bus_data_);
}

bool DBus::isUpdated() const
{
  return is_updated_;
}

void DBus::getData(rm_msgs::msg::DbusData & d_bus_data) const
{
  if (!success_) {
    return;
  }

  rm_dbus::DBusDecodedData decoded{};
  decoded.s_l = d_bus_data.s_l;
  decoded.s_r = d_bus_data.s_r;
  rm_dbus::normalizeDbusData(d_bus_data_, decoded);

  d_bus_data.ch_r_x = decoded.ch_r_x;
  d_bus_data.ch_r_y = decoded.ch_r_y;
  d_bus_data.ch_l_x = decoded.ch_l_x;
  d_bus_data.ch_l_y = decoded.ch_l_y;
  d_bus_data.m_x = decoded.m_x;
  d_bus_data.m_y = decoded.m_y;
  d_bus_data.m_z = decoded.m_z;
  d_bus_data.wheel = decoded.wheel;
  d_bus_data.s_l = decoded.s_l;
  d_bus_data.s_r = decoded.s_r;
  d_bus_data.p_l = decoded.p_l;
  d_bus_data.p_r = decoded.p_r;
  d_bus_data.key_w = decoded.key_w;
  d_bus_data.key_s = decoded.key_s;
  d_bus_data.key_a = decoded.key_a;
  d_bus_data.key_d = decoded.key_d;
  d_bus_data.key_shift = decoded.key_shift;
  d_bus_data.key_ctrl = decoded.key_ctrl;
  d_bus_data.key_q = decoded.key_q;
  d_bus_data.key_e = decoded.key_e;
  d_bus_data.key_r = decoded.key_r;
  d_bus_data.key_f = decoded.key_f;
  d_bus_data.key_g = decoded.key_g;
  d_bus_data.key_z = decoded.key_z;
  d_bus_data.key_x = decoded.key_x;
  d_bus_data.key_c = decoded.key_c;
  d_bus_data.key_v = decoded.key_v;
  d_bus_data.key_b = decoded.key_b;
}
