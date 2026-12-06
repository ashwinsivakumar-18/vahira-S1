// Copyright 2026 SS Automation
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <linux/can.h>

#include <cstdint>
#include <string>

namespace amr100_hardware
{

/// Minimal raw SocketCAN wrapper (classic CAN, 11-bit IDs).
class SocketCan
{
public:
  SocketCan() = default;
  ~SocketCan();
  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  /// Open and bind to an interface such as "can0". Returns false and fills `error` on failure.
  bool open(const std::string & ifname, std::string & error);
  void close();
  bool is_open() const {return fd_ >= 0;}

  /// Send one frame (len <= 8). Non-blocking; returns false if the TX queue is full or on error.
  bool send(uint32_t can_id, const uint8_t * data, uint8_t len);

  /// Receive one frame. timeout_ms = 0 -> non-blocking. Returns false if nothing arrived.
  bool receive(can_frame & frame, int timeout_ms = 0);

private:
  int fd_{-1};
};

}  // namespace amr100_hardware
