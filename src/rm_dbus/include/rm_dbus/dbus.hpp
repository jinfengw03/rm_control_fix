/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cstdint>

#include <rm_msgs/msg/dbus_data.hpp>

#include "rm_dbus/dbus_protocol.hpp"

class DBus
{
public:
  DBus() = default;
  ~DBus();

  DBus(const DBus &) = delete;
  DBus & operator=(const DBus &) = delete;

  bool init(const char * serial);
  void closePort();
  void read();
  void getData(rm_msgs::msg::DbusData & d_bus_data) const;
  bool isUpdated() const;

private:
  void unpack();

  rm_dbus::DBusRawData d_bus_data_{};
  int port_{-1};
  uint8_t buff_[rm_dbus::kDbusFrameSize]{};
  bool is_updated_{false};
  bool success_{false};
};
