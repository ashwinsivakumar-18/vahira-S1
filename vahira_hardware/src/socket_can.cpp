// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#include "vahira_hardware/socket_can.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace vahira_hardware
{

SocketCan::~SocketCan() {close();}

bool SocketCan::open(const std::string & ifname, std::string & error)
{
  close();
  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    error = std::string("socket(): ") + std::strerror(errno);
    return false;
  }

  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    error = "interface '" + ifname + "' not found: " + std::strerror(errno);
    close();
    return false;
  }

  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    error = std::string("bind(): ") + std::strerror(errno);
    close();
    return false;
  }

  const int flags = ::fcntl(fd_, F_GETFL, 0);
  ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
  return true;
}

void SocketCan::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCan::send(uint32_t can_id, const uint8_t * data, uint8_t len)
{
  if (fd_ < 0 || len > 8) {
    return false;
  }
  can_frame frame{};
  frame.can_id = can_id & CAN_SFF_MASK;
  frame.can_dlc = len;
  if (len > 0 && data != nullptr) {
    std::memcpy(frame.data, data, len);
  }
  return ::write(fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
}

bool SocketCan::receive(can_frame & frame, int timeout_ms)
{
  if (fd_ < 0) {
    return false;
  }
  if (timeout_ms > 0) {
    pollfd pfd{fd_, POLLIN, 0};
    if (::poll(&pfd, 1, timeout_ms) <= 0) {
      return false;
    }
  }
  const ssize_t n = ::read(fd_, &frame, sizeof(frame));
  if (n != static_cast<ssize_t>(sizeof(frame))) {
    return false;
  }
  // ignore error / RTR / extended frames
  return (frame.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG)) == 0;
}

}  // namespace vahira_hardware
