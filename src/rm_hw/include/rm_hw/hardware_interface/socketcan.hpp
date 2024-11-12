/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <thread>

#include <linux/can.h>
#include <net/if.h>
#include <rclcpp/rclcpp.hpp>

namespace can
{
class SocketCAN
{
public:
  SocketCAN(rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger);
  ~SocketCAN();

  SocketCAN(const SocketCAN &) = delete;
  SocketCAN & operator=(const SocketCAN &) = delete;

  bool open(
    const std::string & interface,
    std::function<void(const can_frame & frame)> handler,
    int thread_priority);
  void close();
  bool is_open() const;
  void write(can_frame * frame) const;
  bool start_receiver_thread(int thread_priority);

private:
  void receiver_loop();

  ifreq interface_request_{};
  sockaddr_can address_{};
  std::thread receiver_thread_;
  std::atomic<bool> terminate_receiver_thread_{false};
  std::atomic<bool> receiver_thread_running_{false};
  int sock_fd_{-1};
  std::function<void(const can_frame & frame)> reception_handler_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace can
