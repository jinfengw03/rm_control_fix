/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2021, Qiayuan Liao
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#include "rm_hw/hardware_interface/socketcan.hpp"

#include <cerrno>
#include <cstring>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>

namespace can
{
SocketCAN::SocketCAN(rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
: logger_(std::move(logger)), clock_(std::move(clock))
{
}

SocketCAN::~SocketCAN()
{
  close();
}

bool SocketCAN::open(
  const std::string & interface,
  std::function<void(const can_frame & frame)> handler,
  int thread_priority)
{
  close();

  if (interface.empty() || interface.size() >= IFNAMSIZ) {
    RCLCPP_ERROR(logger_, "Invalid CAN interface name: '%s'", interface.c_str());
    return false;
  }

  reception_handler_ = std::move(handler);
  sock_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sock_fd_ == -1) {
    RCLCPP_ERROR(logger_, "Unable to create CAN socket: %s", std::strerror(errno));
    return false;
  }

  std::memset(&interface_request_, 0, sizeof(interface_request_));
  std::strncpy(interface_request_.ifr_name, interface.c_str(), IFNAMSIZ - 1);

  if (::ioctl(sock_fd_, SIOCGIFINDEX, &interface_request_) == -1) {
    RCLCPP_ERROR(
      logger_, "Unable to select CAN interface %s: %s",
      interface_request_.ifr_name, std::strerror(errno));
    close();
    return false;
  }

  std::memset(&address_, 0, sizeof(address_));
  address_.can_family = AF_CAN;
  address_.can_ifindex = interface_request_.ifr_ifindex;
  if (::bind(sock_fd_, reinterpret_cast<struct sockaddr *>(&address_), sizeof(address_)) == -1) {
    RCLCPP_ERROR(
      logger_, "Failed to bind socket to %s: %s",
      interface_request_.ifr_name, std::strerror(errno));
    close();
    return false;
  }

  if (!start_receiver_thread(thread_priority)) {
    close();
    return false;
  }
  return true;
}

void SocketCAN::close()
{
  terminate_receiver_thread_.store(true);
  if (receiver_thread_.joinable()) {
    receiver_thread_.join();
  }
  if (sock_fd_ != -1) {
    ::close(sock_fd_);
    sock_fd_ = -1;
  }
}

bool SocketCAN::is_open() const
{
  return sock_fd_ != -1;
}

void SocketCAN::write(can_frame * frame) const
{
  if (frame == nullptr) {
    return;
  }
  if (!is_open()) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 5000,
      "Unable to write: Socket %s not open", interface_request_.ifr_name);
    return;
  }
  if (::write(sock_fd_, frame, sizeof(can_frame)) == -1) {
    RCLCPP_DEBUG_THROTTLE(
      logger_, *clock_, 5000,
      "Unable to write: %s tx buffer may be full (%s)",
      interface_request_.ifr_name, std::strerror(errno));
  }
}

void SocketCAN::receiver_loop()
{
  receiver_thread_running_.store(true);
  can_frame rx_frame{};

  while (!terminate_receiver_thread_.load()) {
    fd_set descriptors;
    FD_ZERO(&descriptors);
    FD_SET(sock_fd_, &descriptors);

    struct timeval timeout {};
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000;  // 100 ms so shutdown returns promptly

    const int rc = ::select(sock_fd_ + 1, &descriptors, nullptr, nullptr, &timeout);
    if (rc <= 0) {
      continue;
    }

    const ssize_t len = ::read(sock_fd_, &rx_frame, sizeof(can_frame));
    if (len != static_cast<ssize_t>(sizeof(can_frame))) {
      continue;
    }

    if (reception_handler_) {
      reception_handler_(rx_frame);
    }
  }
  receiver_thread_running_.store(false);
}

bool SocketCAN::start_receiver_thread(int thread_priority)
{
  terminate_receiver_thread_.store(false);
  try {
    receiver_thread_ = std::thread(&SocketCAN::receiver_loop, this);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(logger_, "Unable to start receiver thread: %s", ex.what());
    return false;
  }

  if (thread_priority > 0) {
    sched_param sched{};
    sched.sched_priority = thread_priority;
    const int rc = pthread_setschedparam(receiver_thread_.native_handle(), SCHED_FIFO, &sched);
    if (rc != 0) {
      RCLCPP_WARN(
        logger_,
        "Failed to set SCHED_FIFO priority %d on CAN receiver thread: %s",
        thread_priority, std::strerror(rc));
    }
  }
  RCLCPP_INFO(
    logger_, "Started SocketCAN receiver thread for %s", interface_request_.ifr_name);
  return true;
}
}  // namespace can
